#!/usr/bin/env python3
import subprocess
import signal
import sys
import atexit
import rospy
from gazebo_msgs.srv import SpawnModel, SpawnModelRequest
from geometry_msgs.msg import Pose

# ---------- 全局变量，用于清理子进程 ----------
publishers = []

def cleanup():
    """退出时终止所有子进程"""
    for p in publishers:
        if p.poll() is None:   # 还在运行
            p.terminate()
            try:
                p.wait(timeout=2)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()

atexit.register(cleanup)

# 捕获 SIGINT 确保清理
def sigint_handler(sig, frame):
    cleanup()
    sys.exit(0)

signal.signal(signal.SIGINT, sigint_handler)

# ---------- 主流程 ----------
rospy.init_node('spawn_diffbot')

# 1) xacro → urdf 字符串
xacro_path = '/root/project/car_control/urdf/diffbot.urdf.xacro'
urdf_str = subprocess.check_output(
    ['rosrun', 'xacro', 'xacro', xacro_path]
).decode()

# 2) 设进 param server
rospy.set_param('robot_description', urdf_str)

# 3) 启动 robot_state_publisher（后台进程）
pub_proc = subprocess.Popen(['rosrun', 'robot_state_publisher', 'robot_state_publisher'])
publishers.append(pub_proc)
rospy.loginfo('robot_state_publisher started (PID=%d)', pub_proc.pid)

# 4) 等待 Gazebo 服务并 spawn
rospy.wait_for_service('/gazebo/spawn_urdf_model')
spawn = rospy.ServiceProxy('/gazebo/spawn_urdf_model', SpawnModel)

req = SpawnModelRequest()
req.model_name = 'diffbot'
req.model_xml = urdf_str
req.robot_namespace = ''
req.initial_pose = Pose()
req.initial_pose.position.x = 0.0
req.initial_pose.position.y = -1.0
req.initial_pose.position.z = 0.06   # 离地高度
req.reference_frame = 'world'

resp = spawn(req)
if resp.success:
    rospy.loginfo('diffbot spawned: %s', resp.status_message)
else:
    rospy.logerr('spawn FAILED: %s', resp.status_message)
    cleanup()
    sys.exit(1)

# 5) 保持运行，等待 Ctrl+C
rospy.loginfo('All nodes running. Press Ctrl+C to stop.')
rospy.spin()