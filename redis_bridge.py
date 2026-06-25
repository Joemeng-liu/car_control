#!/usr/bin/env python3
"""Redis <-> ROS 桥接（独立进程）

功能：
- 订阅 Redis 通道 `car:commands`，解析命令并调用 `CarController`。
- 周期性发布 `car:status` 到 Redis。
- 在命令完成或失败时发布 `car:task_result`。
- target_searching: 向 `/car/start_search` 发布字符串，监听 `/car/goal_point` (Float32MultiArray [x,y,yaw])，收到后发布 task_result（且不打断移动任务）。

运行前提：本脚本假定 ROS 环境已配置并能导入 `rospy` 与 `nav_msgs.msg.Odometry`，并且 `con/src/run_car/script/car_move_contorl.py` 中的 `CarController` 可被导入并实例化。
"""

import os
import json
import time
import math
import threading
import uuid
from datetime import datetime

import redis
import rospy
from std_msgs.msg import String
from std_msgs.msg import Float32MultiArray
from nav_msgs.msg import Odometry
from collections import deque

from script.car_move_contorl import CarController


def now_iso():
    return datetime.utcnow().replace(microsecond=0).isoformat()


class RedisBridge:
    def __init__(self,
                 redis_host='localhost', redis_port=6379,
                 status_rate=2, task_timeout=1000):
        self.redis_host = redis_host
        self.redis_port = redis_port
        self.status_rate = status_rate
        self.task_timeout = task_timeout

        # ROS + controller
        rospy.loginfo('Starting CarController inside RedisBridge')
        # RedisBridge already initializes the ROS node (in main), avoid re-initializing inside controller
        self.controller = CarController(init_node=False)
        self.controller_thread = threading.Thread(target=self.controller.run, daemon=True)
        self.controller_thread.start()

        # odom cache for status
        self.odom_lock = threading.Lock()
        self.odom = {'x': 0.0, 'y': 0.0, 'vx': 0.0, 'vy': 0.0}
        rospy.Subscriber('/my_car/odom', Odometry, self._odom_cb)

        # search topic interactions (support protocol and legacy topic names)
        self.search_pub = rospy.Publisher('/car/search_target/start', String, queue_size=1)
        # store up to 5 detected points for target_searching with dedup threshold 0.2m
        self.search_results = deque(maxlen=5)
        self.search_results_lock = threading.Lock()
        self.goal_event = threading.Event()
        self.goal_lock = threading.Lock()
        self.goal_point = None
        self.start_car = True  # whether to start the car controller (can be disabled for testing)
        self.base = [0.0, 0.0]  # fallback base; updated to first odom position on startup
        # subscribe both legacy and protocol goal topics
        rospy.Subscriber('/car/detect_target/point', Float32MultiArray, self._goal_point_cb)

        # moving task cancellation
        self.current_move_cancel_event = None
        self.move_lock = threading.Lock()
        self.current_moving_task = None

        # Redis client
        self.r = redis.Redis(host=self.redis_host, port=self.redis_port, decode_responses=True)
        self.pubsub = self.r.pubsub(ignore_subscribe_messages=True)
        self.pubsub.subscribe('car:commands')

        # pending tasks (task_id -> threading.Event/result)
        self.pending = {}

        self.running = True

        # threads
        self.listener_thread = threading.Thread(target=self._redis_listener_loop, daemon=True)
        self.status_thread = threading.Thread(target=self._status_loop, daemon=True)

        self.listener_thread.start()
        self.status_thread.start()

    def _odom_cb(self, msg: Odometry):
        with self.odom_lock:
            self.odom['x'] = msg.pose.pose.position.x
            self.odom['y'] = msg.pose.pose.position.y
            self.odom['vx'] = msg.twist.twist.linear.x
            self.odom['vy'] = msg.twist.twist.linear.y
            if self.start_car:
                self.base = [self.odom['x'], self.odom['y']]
                self.start_car = False

    def _goal_point_cb(self, msg: Float32MultiArray):
        # accept points from vision/sensor modules; dedupe and store up to 5
        arr = list(msg.data)
        if len(arr) < 2:
            return
        try:
            ptx = float(arr[0]); pty = float(arr[1]); ptz = float(arr[2]) if len(arr) >= 3 else 0.0
        except Exception:
            return
        with self.search_results_lock:
            # dedupe by distance < 0.2m
            duplicate = False
            for (sx, sy, sz) in self.search_results:
                if math.hypot(sx - ptx, sy - pty) < 0.2:
                    duplicate = True
                    break
            if not duplicate:
                self.search_results.append((ptx, pty, ptz))
        # set last goal_point for backward compatibility single-wait callers
        with self.goal_lock:
            self.goal_point = (ptx, pty, ptz)
            print(f"Received goal point: {self.goal_point}")
            self.goal_event.set()

    def _redis_listener_loop(self):
        while not rospy.is_shutdown() and self.running:
            try:
                msg = self.pubsub.get_message(timeout=1)
            except Exception as e:
                rospy.logerr('Redis pubsub error: %s', e)
                time.sleep(1)
                continue
            if not msg:
                continue
            try:
                data = json.loads(msg['data']) if isinstance(msg['data'], str) else msg['data']
            except Exception as e:
                rospy.logerr('Invalid JSON command: %s', e)
                continue
            threading.Thread(target=self._handle_command, args=(data,), daemon=True).start()

    def _status_loop(self):
        while not rospy.is_shutdown() and self.running:
            status = self._build_status()
            try:
                self.r.publish('car:status', json.dumps(status))
            except Exception as e:
                rospy.logerr('Failed to publish car:status: %s', e)
            time.sleep(1.0 / max(0.1, float(self.status_rate)))

    def _build_status(self):
        with self.odom_lock:
            x = round(self.odom['x'], 2)
            y = round(self.odom['y'], 2)
            vx = round(self.odom['vx'], 2)
            vy = round(self.odom['vy'], 2)
        mode_map = {
            'STOP': 'PARKED',
            'LINEAR': 'DRIVING',
            'ANGULAR': 'TURNING',
            'POSITION': 'DRIVING',
            'YAW': 'TURNING'
        }
        state = mode_map.get(self.controller.mode, 'PAUSED')
        status = {
            'state': state,
            'position': [x, y],
            'heading': math.degrees(round(self.controller.yaw, 2)),
            'velocity': [vx, vy],
            'is_moving': self.controller.mode in ('LINEAR', 'POSITION'),
            'is_parked': self.controller.mode == 'STOP',
            'is_turning': self.controller.mode in ('ANGULAR', 'YAW')
        }
        return status

    def _handle_command(self, data):
        action = data.get('action_type') or data.get('action')
        params = data.get('params', {}) if isinstance(data.get('params', {}), dict) else {}
        task_id = data.get('task_id') or uuid.uuid4().hex[:8]
        rospy.loginfo('Received command %s task_id=%s params=%s', action, task_id, params)

        # helper to publish task_result
        def publish_result(success, message=''):
            res = {
                'task_id': task_id,
                'action_type': action,
                'success': bool(success),
                'message': message,
                'timestamp': now_iso()
            }
            try:
                self.r.publish('car:task_result', json.dumps(res))
            except Exception as e:
                rospy.logerr('Failed to publish task_result: %s', e)

        # Movement commands interrupt each other (except target_searching)
        moving_actions = ('set_velocity', 'point_move', 'move', 'rotate', 'fixed_circle', 'return_to_base')

        def clear_current_moving(taskid):
            with self.move_lock:
                if self.current_moving_task == taskid:
                    self.current_moving_task = None
                    self.current_move_cancel_event = None

        if action in moving_actions:
            # cancel any running moving task using its cancel event, then create a new cancel event
            with self.move_lock:
                if self.current_moving_task is not None and self.current_move_cancel_event is not None:
                    rospy.loginfo('Cancelling previous moving task %s', self.current_moving_task)
                    try:
                        self.current_move_cancel_event.set()
                    except Exception:
                        pass
                # create new cancel event for this task
                new_cancel = threading.Event()
                self.current_move_cancel_event = new_cancel
                self.current_moving_task = task_id

        if action == 'set_velocity':
            # protocol: linear required (m/s), angular optional (deg/s)
            if 'linear' not in params:
                publish_result(False, 'missing linear')
                return
            try:
                linear = float(params.get('linear', 0.0))
                angular_deg = float(params.get('angular', 0.0))
            except Exception:
                publish_result(False, 'invalid linear/angular')
                return
            # convert angular from deg/s to rad/s for controller
            angular = math.radians(angular_deg)
            # start a repeating worker to keep sending velocity until cancelled
            cancel_event = self.current_move_cancel_event

            def velocity_worker(taskid, lin, ang, cancel_evt):
                # publish initial command repeatedly to keep controller in LINEAR/ANGULAR mode
                try:
                    while not rospy.is_shutdown() and (cancel_evt is None or not cancel_evt.is_set()):
                        try:
                            self.controller.set_velocity(lin, ang)
                        except Exception:
                            rospy.logerr('controller.set_velocity failed')
                        time.sleep(0.1)
                finally:
                    # final stop: send zero velocity to ensure vehicle stops
                    try:
                        self.controller.set_velocity(0.0, 0.0)
                    except Exception:
                        pass
                    # publish final task_result
                    final = {
                        'task_id': taskid,
                        'action_type': 'set_velocity',
                        'success': True,
                        'message': 'stopped' if (cancel_evt is not None and cancel_evt.is_set()) else 'finished',
                        'timestamp': now_iso()
                    }
                    try:
                        self.r.publish('car:task_result', json.dumps(final))
                    except Exception as e:
                        rospy.logerr('Failed to publish final set_velocity task_result: %s', e)
                    # clear moving task reference if this task still owns it
                    try:
                        clear_current_moving(taskid)
                    except Exception:
                        pass

            # start worker
            threading.Thread(target=velocity_worker, args=(task_id, linear, angular, cancel_event), daemon=True).start()
            publish_result(True, 'velocity_started')

        elif action == 'point_move':
            # point_move expects coordinate [x,y,heading]
            coord = params.get('coordinate') or params.get('target')
            if not coord or len(coord) < 2:
                publish_result(False, 'invalid coordinate')
                return
            try:
                x = float(coord[0]); y = float(coord[1])
            except Exception:
                publish_result(False, 'invalid coordinate')
                return
            # fill heading from coordinate or current yaw
            if len(coord) >= 3 and coord[2] is not None:
                try:
                    heading_deg = float(coord[2])
                    heading_rad = math.radians(heading_deg)
                except Exception:
                    publish_result(False, 'invalid heading')
                    return
            else:
                # use current controller yaw (already in radians)
                heading_rad = float(self.controller.yaw)

            # set goal and wait for completion
            try:
                self.controller.set_goal_pose((x, y), final_yaw=heading_rad)
            except Exception as e:
                publish_result(False, 'controller error: %s' % e)
                return

            # wait until goal cleared or timeout or cancelled
            start = time.time()
            cancel_event = self.current_move_cancel_event
            while time.time() - start < self.task_timeout:
                if cancel_event is not None and cancel_event.is_set():
                    publish_result(False, 'cancelled')
                    try:
                        clear_current_moving(task_id)
                    except Exception:
                        pass
                    break
                # consider success when controller no longer has a goal or mode changed
                if self.controller.goal_pose is None or self.controller.mode != 'POSITION':
                    publish_result(True, 'reached')
                    try:
                        clear_current_moving(task_id)
                    except Exception:
                        pass
                    break
                time.sleep(0.2)
            else:
                publish_result(False, 'timeout')
                try:
                    clear_current_moving(task_id)
                except Exception:
                    pass

        elif action == 'move':
            # move: orientation (deg), distance (m), relative (bool)
            try:
                orientation = float(params.get('orientation'))
                distance = float(params.get('distance'))
            except Exception:
                publish_result(False, 'invalid orientation/distance')
                return
            relative = bool(params.get('relative', False))

            # get current position from odom
            with self.odom_lock:
                cx = float(self.odom.get('x', 0.0))
                cy = float(self.odom.get('y', 0.0))
            if relative:
                # orientation is relative to car heading: 0=front, 90=right
                angle_rad = float(self.controller.yaw) + math.radians(orientation)
            else:
                # protocol: 0=North,90=East -> convert to controller frame (x East = 0)
                angle_rad = math.radians(90.0 - orientation)

            tx = cx + distance * math.cos(angle_rad)
            ty = cy + distance * math.sin(angle_rad)

            try:
                self.controller.set_goal_pose((tx, ty), final_yaw=None)
            except Exception as e:
                publish_result(False, 'controller error: %s' % e)
                return

            # wait for completion similar to point_move
            start = time.time()
            cancel_event = self.current_move_cancel_event
            while time.time() - start < self.task_timeout:
                if cancel_event is not None and cancel_event.is_set():
                    publish_result(False, 'cancelled')
                    try:
                        clear_current_moving(task_id)
                    except Exception:
                        pass
                    break
                if self.controller.goal_pose is None or self.controller.mode != 'POSITION':
                    publish_result(True, 'reached')
                    try:
                        clear_current_moving(task_id)
                    except Exception:
                        pass
                    break
                time.sleep(0.2)
            else:
                publish_result(False, 'timeout')
                try:
                    clear_current_moving(task_id)
                except Exception:
                    pass

        elif action == 'rotate':
            # rotate to angle (degrees)
            angle = params.get('angle')
            direction = params.get('direction')
            if angle is None and direction is None:
                publish_result(False, 'invalid rotate params')
                return
            if angle is not None:
                yaw_rad = math.radians(float(angle))
                self.controller.set_goal_yaw(yaw_rad)
                start = time.time()
                while time.time() - start < self.task_timeout:
                    if self.current_move_cancel_event is not None and self.current_move_cancel_event.is_set():
                        publish_result(False, 'cancelled')
                        try:
                            clear_current_moving(task_id)
                        except Exception:
                            pass
                        break
                    if self.controller.goal_yaw is None and self.controller.mode != 'YAW':
                        publish_result(True, 'rotated')
                        try:
                            clear_current_moving(task_id)
                        except Exception:
                            pass
                        break
                    time.sleep(0.2)
                else:
                    publish_result(False, 'timeout')
                    try:
                        clear_current_moving(task_id)
                    except Exception:
                        pass
            else:
                # continuous angular velocity: run a worker until cancelled
                ang = float(direction or 1.0)
                cancel_event = self.current_move_cancel_event

                def angular_worker(taskid, ang_vel, cancel_evt):
                    try:
                        while not rospy.is_shutdown() and (cancel_evt is None or not cancel_evt.is_set()):
                            self.controller.set_angular_velocity(ang_vel)
                            time.sleep(0.1)
                    finally:
                        # stop angular motion
                        try:
                            self.controller.set_angular_velocity(0.0)
                        except Exception:
                            pass
                        final = {
                            'task_id': taskid,
                            'action_type': 'rotate',
                            'success': True,
                            'message': 'stopped' if (cancel_evt is not None and cancel_evt.is_set()) else 'finished',
                            'timestamp': now_iso()
                        }
                        try:
                            self.r.publish('car:task_result', json.dumps(final))
                        except Exception as e:
                            rospy.logerr('Failed to publish final rotate task_result: %s', e)
                    try:
                        clear_current_moving(taskid)
                    except Exception:
                        pass

                threading.Thread(target=angular_worker, args=(task_id, ang, cancel_event), daemon=True).start()
                publish_result(True, 'angular_started')

        elif action == 'stop_action':
            # stop controller and cancel any running moving task
            self.controller.stop()
            with self.move_lock:
                if self.current_move_cancel_event is not None:
                    try:
                        self.current_move_cancel_event.set()
                    except Exception:
                        pass
            publish_result(True, 'stopped')

        elif action == 'fixed_circle':
            # simplified: generate N points around center and loop until cancelled
            point = params.get('point') or [0.0, 0.0]
            radius = float(params.get('radius', 2.0))
            try:
                cx = float(point[0]); cy = float(point[1])
            except Exception:
                publish_result(False, 'invalid center')
                return

            def circle_worker(taskid, cancel_event):
                n = 8
                idx = 0
                while not rospy.is_shutdown():
                    if cancel_event is not None and cancel_event.is_set():
                        break
                    angle = 2 * math.pi * (idx % n) / n
                    tx = cx + radius * math.cos(angle)
                    ty = cy + radius * math.sin(angle)
                    try:
                        self.controller.set_goal_pose((tx, ty), final_yaw=None)
                    except Exception:
                        rospy.logerr('circle worker set_goal_pose error')
                        break
                    # wait for reaching point or cancellation
                    start = time.time()
                    local_cancel = cancel_event
                    while time.time() - start < 30:
                        if local_cancel is not None and local_cancel.is_set():
                            break
                        if self.controller.goal_pose is None or self.controller.mode != 'POSITION':
                            break
                        time.sleep(0.2)
                    idx += 1
                # finished
                try:
                    # Per protocol: fixed_circle does not auto-send completion.
                    # Only publish when cancelled so Agent can observe stop.
                    if cancel_event is not None and cancel_event.is_set():
                        self.r.publish('car:task_result', json.dumps({
                            'task_id': taskid, 'action_type': 'fixed_circle', 'success': False,
                            'message': 'cancelled', 'timestamp': now_iso()
                        }))
                except Exception:
                    pass
                try:
                    clear_current_moving(taskid)
                except Exception:
                    pass

            # start worker with the current cancel event
            threading.Thread(target=circle_worker, args=(task_id, self.current_move_cancel_event), daemon=True).start()
            publish_result(True, 'fixed_circle_started')

        elif action == 'target_searching':
            desc = params.get('description', '')
            # do not interrupt movement
            try:
                # publish to both legacy and protocol search topics
                self.search_pub.publish(String(data=str(desc)))
                # immediate first-stage feedback per protocol
                publish_result(True, 'waiting for detection')
            except Exception as e:
                publish_result(False, 'publish search failed: %s' % e)
                return
            # wait for detections (stored in self.search_results by _goal_point_cb)
            deadline = time.time() + float(self.task_timeout)
            found = []
            while time.time() < deadline:
                with self.search_results_lock:
                    if len(self.search_results) > 0:
                        found = list(self.search_results)
                        # clear stored results for next call
                        self.search_results.clear()
                        break
                # also honor legacy single-goal event
                if self.goal_event.wait(timeout=0.5):
                    with self.goal_lock:
                        if self.goal_point is not None:
                            found = [self.goal_point]
                            self.goal_point = None
                        self.goal_event.clear()
                        break
            if not found:
                publish_result(False, 'search timeout')
                return
            # publish one task_result per detected coordinate (message as 'x, y, z')
            for (sx, sy, sz) in found:
                msg_str = '%.3f, %.3f, %.3f' % (sx, sy, sz)
                try:
                    self.r.publish('car:task_result', json.dumps({
                        'task_id': task_id,
                        'action_type': 'target_searching',
                        'success': True,
                        'message': msg_str,
                        'timestamp': now_iso()
                    }))
                except Exception as e:
                    rospy.logerr('failed to publish task_result for search: %s', e)

        elif action == 'return_to_base':
            # return to configured base point (ROS param ~base_point or env REDIS_BASE_POINT) or (0,0)
            base = None
            try:
                bp = rospy.get_param('~base_point', None)
                if bp and isinstance(bp, (list, tuple)) and len(bp) >= 2:
                    base = (float(bp[0]), float(bp[1]))
            except Exception:
                base = None
            if base is None:
                env_bp = os.environ.get('REDIS_BASE_POINT')
                if env_bp:
                    try:
                        parts = [float(x) for x in env_bp.split(',')]
                        if len(parts) >= 2:
                            base = (parts[0], parts[1])
                    except Exception:
                        base = None
            if base is None:
                base = self.base
            try:
                # stop LINEAR/ANGULAR so POSITION control loop can take over
                self.controller.stop()
                self.controller.set_goal_pose((base[0], base[1]), final_yaw=None)
            except Exception as e:
                publish_result(False, 'controller error: %s' % e)
                return
            # wait for arrival
            start = time.time()
            cancel_event = self.current_move_cancel_event
            while time.time() - start < self.task_timeout:
                if cancel_event is not None and cancel_event.is_set():
                    publish_result(False, 'cancelled')
                    try:
                        self.controller.stop()
                    except Exception:
                        pass
                    try:
                        clear_current_moving(task_id)
                    except Exception:
                        pass
                    break
                # success only when navigation finished (goal cleared and controller stopped)
                if self.controller.goal_pose is None and self.controller.mode == 'STOP':
                    publish_result(True, 'reached_base')
                    try:
                        clear_current_moving(task_id)
                    except Exception:
                        pass
                    break
                time.sleep(0.2)
            else:
                publish_result(False, 'timeout')
                try:
                    self.controller.stop()
                except Exception:
                    pass
                try:
                    clear_current_moving(task_id)
                except Exception:
                    pass

        else:
            rospy.logwarn('Unknown action: %s', action)
            publish_result(False, 'unknown_action')

        # clear moving task id if it was this one
        # NOTE: moving tasks now clear `current_moving_task` themselves when they finish.
        # Do not clear here to avoid losing reference to cancel events immediately.

    def stop(self):
        self.running = False
        try:
            self.pubsub.close()
        except Exception:
            pass


def main():
    rospy.init_node('redis_bridge_node', anonymous=False)
    host = os.environ.get('REDIS_HOST', 'localhost')
    port = int(os.environ.get('REDIS_PORT', '6379'))
    status_rate = float(rospy.get_param('~status_rate', 2.0))
    task_timeout = int(rospy.get_param('~task_timeout', 1000))

    bridge = RedisBridge(redis_host=host, redis_port=port, status_rate=status_rate, task_timeout=task_timeout)

    rospy.loginfo('RedisBridge running, connected to %s:%s', host, port)
    try:
        rospy.spin()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.stop()


if __name__ == '__main__':
    main()
