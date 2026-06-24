#!/usr/bin/env python
"""CarController - 控制底层节点

功能：
- 订阅 `/my_car/odom`（nav_msgs/Odometry）获取当前位姿
- 对外提供函数接口用于设置目标（不通过话题接收目标）
  - 调用 `set_goal_pose(x, y, final_yaw=None, face='head')` 触发位置控制（两阶段：先旋转对准 head/tail 再前进）
  - 调用 `set_goal_yaw(yaw)` 触发偏航控制
  - 调用 `set_velocity(linear_x)` 触发线速度直接控制（LINEAR）
  - 调用 `set_angular_velocity(angular_z)` 触发角速度直接控制（ANGULAR）
  - 调用 `stop()` 立即停止
- 发布 `/my_car/cmd_vel`（geometry_msgs/Twist）到底层，订阅 `/my_car/odom` 获取位姿

控制策略（已实现）：
- 五态状态机：STOP, LINEAR, ANGULAR, POSITION, YAW
- POSITION：两阶段子态 ROTATE_TO_FACE -> DRIVE；到达位置后若给出 final_yaw 则进入 YAW
- 位置：PID 控制前向速度，速度限制 [0.2, 1.5]，目标容差 0.3 m
- 角度：渐进或恒定角速度旋转直到偏差 < 0.1 rad
- 速度/角速度：直接转发（带超时返回 STOP）
"""

import math
import threading
import rospy
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry


def angle_diff(target, source):
    """返回 target - source 的最小角差，范围 [-pi, pi]"""
    d = target - source
    while d > math.pi:
        d -= 2 * math.pi
    while d < -math.pi:
        d += 2 * math.pi
    return d


class PID:
    def __init__(self, kp=1.0, ki=0.0, kd=0.0, imax=None):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.imax = imax
        self.last_err = 0.0
        self.integral = 0.0

    def reset(self):
        self.last_err = 0.0
        self.integral = 0.0

    def update(self, err, dt):
        if dt <= 0.0:
            return 0.0
        self.integral += err * dt
        if self.imax is not None:
            self.integral = max(-self.imax, min(self.imax, self.integral))
        deriv = (err - self.last_err) / dt
        out = self.kp * err + self.ki * self.integral + self.kd * deriv
        self.last_err = err
        return out


class CarController(object):
    STATES = ('STOP', 'LINEAR', 'ANGULAR', 'POSITION', 'YAW')
    POS_SUBMODES = ('ROTATE_TO_FACE', 'DRIVE')

    def __init__(self, init_node=True):
        # Allow caller to control ROS node initialization to avoid duplicate init_node calls
        if init_node:
            rospy.init_node('car_move_control', anonymous=False)

        # topics
        self.cmd_topic = rospy.get_param('~cmd_topic', '/my_car/cmd_vel')
        self.odom_topic = rospy.get_param('~odom_topic', '/my_car/odom')

        # position PID params
        kp = rospy.get_param('~pos_kp', 0.8)
        ki = rospy.get_param('~pos_ki', 0.1)
        kd = rospy.get_param('~pos_kd', 0.1)
        self.pid = PID(kp, ki, kd, imax=1.0)
        self.min_speed = rospy.get_param('~min_speed', 0.2)
        self.max_speed = rospy.get_param('~max_speed', 1.5)
        self.pos_tolerance = rospy.get_param('~pos_tolerance', 0.3)

        # yaw control params
        self.yaw_tolerance = rospy.get_param('~yaw_tolerance', 0.1)
        self.yaw_ang_vel = rospy.get_param('~yaw_ang_vel', 0.5)
        self.yaw_rate_max = rospy.get_param('~yaw_rate_max', 1.5)
        self.heading_gain = rospy.get_param('~heading_gain', 1.0)  # P gain for heading correction during drive

        # direct mode timeouts
        self.direct_timeout = rospy.get_param('~direct_timeout', 0.5)
        self.odom_timeout = rospy.get_param('~odom_timeout', 1.0)

        # control loop
        self.control_rate = rospy.get_param('~control_rate', 20)

        # state
        self.mode = 'STOP'
        self.mode_lock = threading.Lock()

        # odom state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.odom_time = rospy.Time.now()

        # POSITION targets and submode
        self.goal_pose = None  # (x, y)
        self.goal_final_yaw = None  # optional final yaw
        self.goal_face = 'head'  # 'head' or 'tail'
        self.pos_submode = None

        # YAW target
        self.goal_yaw = None

        # direct control bookkeeping
        self.last_linear_cmd_time = None
        self.last_angular_cmd_time = None

        # publishers / subscribers
        self.pub = rospy.Publisher(self.cmd_topic, Twist, queue_size=1)
        rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb)

        rospy.on_shutdown(self.on_shutdown)

        rospy.loginfo('CarController initialized (five-state, two-stage position)')
        # Note: do NOT start the main loop inside __init__ so external callers
        # can instantiate and control the run loop (useful for testing).

    def odom_cb(self, msg):
        self.odom_time = msg.header.stamp
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)

    # Public API
    def set_goal_pose(self, pose, final_yaw=None, face='head'):
        """Set a position goal.
        Accepts PoseStamped or (x,y) tuple/list or two floats via pose=(x,y).
        final_yaw (radians) optional: if provided, after arriving will rotate to this yaw.
        face: 'head' (默认) 或 'tail'，指定第一阶段朝向目标点的方向。
        """
        if isinstance(pose, PoseStamped):
            gx = pose.pose.position.x
            gy = pose.pose.position.y
        elif isinstance(pose, (list, tuple)) and len(pose) == 2:
            gx = float(pose[0])
            gy = float(pose[1])
        else:
            raise TypeError('pose must be PoseStamped or (x,y) tuple')

        self.goal_pose = (gx, gy)
        self.goal_final_yaw = None if final_yaw is None else float(final_yaw)
        self.goal_face = 'tail' if str(face).lower() == 'tail' else 'head'
        self.pos_submode = 'ROTATE_TO_FACE'
        with self.mode_lock:
            self.mode = 'POSITION'
        self.pid.reset()
        rospy.loginfo('set_goal_pose -> POSITION mode: goal=(%.3f, %.3f) final_yaw=%s face=%s', gx, gy,
                      ('None' if self.goal_final_yaw is None else '%.3f' % self.goal_final_yaw), self.goal_face)

    def set_goal_yaw(self, yaw):
        """Set absolute yaw goal (radians)."""
        self.goal_yaw = float(yaw)
        with self.mode_lock:
            self.mode = 'YAW'
        rospy.loginfo('set_goal_yaw -> YAW mode: yaw=%.3f', self.goal_yaw)

    def set_velocity(self, linear_x, angular_z=0.0):
        """Direct linear (and optional angular) velocity control -> LINEAR mode."""
        cmd = Twist()
        cmd.linear.x = float(linear_x)
        cmd.angular.z = float(angular_z)
        self.pub.publish(cmd)
        self.last_linear_cmd_time = rospy.Time.now()
        with self.mode_lock:
            self.mode = 'LINEAR'
        #rospy.loginfo('set_velocity -> LINEAR mode: linear=%.3f angular=%.3f', cmd.linear.x, cmd.angular.z)

    def set_angular_velocity(self, angular_z):
        """Direct angular velocity control -> ANGULAR mode."""
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = float(angular_z)
        self.pub.publish(cmd)
        self.last_angular_cmd_time = rospy.Time.now()
        with self.mode_lock:
            self.mode = 'ANGULAR'
        #rospy.loginfo('set_angular_velocity -> ANGULAR mode: angular=%.3f', cmd.angular.z)

    def stop(self):
        """Immediate stop and enter STOP mode."""
        self.pub.publish(Twist())
        with self.mode_lock:
            self.mode = 'STOP'
        # clear targets
        self.goal_pose = None
        self.goal_final_yaw = None
        self.goal_yaw = None
        self.pos_submode = None
        rospy.loginfo('stop -> STOP mode')

    def on_shutdown(self):
        rospy.loginfo('Shutting down CarController, sending zero cmd')
        self.pub.publish(Twist())

    def run(self):
        rate = rospy.Rate(self.control_rate)
        last_time = rospy.Time.now()
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            dt = (now - last_time).to_sec()
            last_time = now

            # odom freshness
            if (now - self.odom_time).to_sec() > self.odom_timeout:
                rospy.logwarn_throttle(5, 'No odom received, entering STOP')
                self.stop()
                rate.sleep()
                continue

            with self.mode_lock:
                mode = self.mode

            if mode == 'POSITION' and self.goal_pose is not None:
                gx, gy = self.goal_pose
                dx = gx - self.x
                dy = gy - self.y
                dist = math.hypot(dx, dy)

                if self.pos_submode == 'ROTATE_TO_FACE':
                    # compute target yaw depending on face
                    target_yaw = math.atan2(dy, dx)
                    if self.goal_face == 'tail':
                        target_yaw += math.pi
                    target_yaw = (target_yaw + math.pi) % (2 * math.pi) - math.pi
                    yaw_err = angle_diff(target_yaw, self.yaw)
                    if abs(yaw_err) <= self.yaw_tolerance:
                        # aligned, switch to drive
                        self.pos_submode = 'DRIVE'
                        rospy.loginfo('POSITION: aligned to face, switching to DRIVE')
                        self.pid.reset()
                    else:
                        # rotate towards target yaw with limited rate (proportional up to yaw_ang_vel)
                        w = math.copysign(min(self.yaw_ang_vel, max(0.05, abs(yaw_err) * 1.0)), yaw_err)
                        w = max(-self.yaw_rate_max, min(self.yaw_rate_max, w))
                        cmd = Twist()
                        cmd.linear.x = 0.0
                        cmd.angular.z = w
                        self.pub.publish(cmd)

                elif self.pos_submode == 'DRIVE':
                    if dist <= self.pos_tolerance:
                        # reached position
                        self.pub.publish(Twist())
                        rospy.loginfo('Position reached (%.3f m)', dist)
                        # either go to final yaw or stop
                        if self.goal_final_yaw is not None:
                            # set yaw target and switch
                            self.set_goal_yaw(self.goal_final_yaw)
                        else:
                            with self.mode_lock:
                                self.mode = 'STOP'
                            self.goal_pose = None
                            self.pos_submode = None
                        continue

                    # heading to goal (want to go forward toward goal)
                    target_yaw = math.atan2(dy, dx)
                    yaw_err = angle_diff(target_yaw, self.yaw)

                    # forward speed from PID on distance
                    v_cmd = self.pid.update(dist, dt)
                    v_cmd = max(0.0, v_cmd)
                    if v_cmd > 0.0 and v_cmd < self.min_speed:
                        v_cmd = self.min_speed
                    v_cmd = min(self.max_speed, v_cmd)

                    # heading correction P
                    w_cmd = self.heading_gain * yaw_err
                    w_cmd = max(-self.yaw_rate_max, min(self.yaw_rate_max, w_cmd))

                    cmd = Twist()
                    cmd.linear.x = v_cmd
                    cmd.angular.z = w_cmd
                    self.pub.publish(cmd)

                else:
                    # safety: if submode missing, reset to ROTATE_TO_FACE
                    self.pos_submode = 'ROTATE_TO_FACE'

            elif mode == 'YAW' and self.goal_yaw is not None:
                yaw_err = angle_diff(self.goal_yaw, self.yaw)
                if abs(yaw_err) <= self.yaw_tolerance:
                    self.pub.publish(Twist())
                    rospy.loginfo('Yaw goal reached (%.3f rad)', yaw_err)
                    with self.mode_lock:
                        self.mode = 'STOP'
                    self.goal_yaw = None
                else:
                    # proportional-ish angular command capped by yaw_ang_vel / yaw_rate_max
                    w = math.copysign(min(self.yaw_ang_vel, max(0.05, abs(yaw_err) * 0.8)), yaw_err)
                    w = max(-self.yaw_rate_max, min(self.yaw_rate_max, w))
                    cmd = Twist()
                    cmd.linear.x = 0.0
                    cmd.angular.z = w
                    self.pub.publish(cmd)

            elif mode == 'LINEAR':
                # if recent linear command existed (we publish once at set), keep until timeout
                if self.last_linear_cmd_time is None or (now - self.last_linear_cmd_time).to_sec() > self.direct_timeout:
                    with self.mode_lock:
                        self.mode = 'STOP'
                # otherwise do nothing: the last set_velocity already published a Twist

            elif mode == 'ANGULAR':
                if self.last_angular_cmd_time is None or (now - self.last_angular_cmd_time).to_sec() > self.direct_timeout:
                    with self.mode_lock:
                        self.mode = 'STOP'
                # otherwise last angular cmd already published

            else:  # STOP or unknown
                self.pub.publish(Twist())

            rate.sleep()


if __name__ == '__main__':
    try:
        controller = CarController()
        controller.run()
    except rospy.ROSInterruptException:
        pass