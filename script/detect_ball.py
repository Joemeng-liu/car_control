#!/usr/bin/env python3
# coding=utf-8

import rospy
from sensor_msgs.msg import Image, RegionOfInterest
from std_msgs.msg import Bool, Int8, Float32MultiArray , String
from cv_bridge import CvBridge
import numpy as np
from ultralytics import YOLO
from gps2enu import  gaol2pose  # 导入ENU转换类
from geometry_msgs.msg import PoseStamped
import math
import copy
import cv2
from nav_msgs.msg import Odometry
import collections


class YoloWorldNode(object):
    def __init__(self):
        rospy.init_node('yoloworld_node', anonymous=True)
        rospy.loginfo("YOLOWorld节点初始化...")

        # 初始化YOLO模型（请根据实际权重路径修改）
        self.yolo_model = YOLO("/root/project/con/src/detect.pt")
        self.drone_detect_start = False
        self.drone_pose_updated = False
        self.pose_buffer = collections.deque(maxlen=300)
        self.current_pose = None

        self.car_detect_start  = False
        self.car_pose_updated = False

        # 订阅图像话题
        self.drone_image_sub = rospy.Subscriber(
            "/iris/usb_cam/image_raw",
            Image,
            self.drone_image_callback,
            queue_size=1
        )

        self.car_image_sub = rospy.Subscriber(
            "/car_cam/image_raw",
            Image,
            self.car_image_callback,
            queue_size=1
        )
        self.pose_sub = rospy.Subscriber(
            '/mavros/local_position/pose',
            PoseStamped,
            self.drone_pose_cb
        )
        self.car_odom_sub = rospy.Subscriber(
            '/my_car/odom',
            Odometry,
            self.car_odom_cb
        )
        self.drone_search_target = rospy.Subscriber('/drone/search_target/start', String, self.drone_search_target_callback)
        self.car_search_target = rospy.Subscriber('/car/search_target/start', String, self.car_search_target_callback)
        
        # 发布检测结果
        self.tracked_roi_pub = rospy.Publisher('/tracked_object_roi', RegionOfInterest, queue_size=10)
        self.drone_detect_target_pub = rospy.Publisher('/drone/detect_target/point', Float32MultiArray,queue_size=10) 
        self.car_detect_target_pub = rospy.Publisher('/car/detect_target/point', Float32MultiArray,queue_size=10)

        #self.image_timer = rospy.Timer(rospy.Duration.from_sec(0.5), self.save_img)
        self.br = CvBridge()
        self.frame = None
        rospy.loginfo("节点初始化完成")

    def save_img(self,event):
        if self.drone_detect_start and self.frame is not None:
            time_now = rospy.Time.now()
            filename = f"image_{time_now.to_sec():.3f}.jpg"
            cv2.imwrite(filename, self.frame)

    def drone_pose_cb(self, msg):
        """处理位置更新回调"""
        self.current_pose = msg
        self.drone_pose_updated = True
        self.pose_buffer.append((msg.header.stamp.to_sec(), copy.deepcopy(msg)))

    def get_pose_at_time(self, target_time_sec):
        """返回不晚于 target_time_sec 的最近一条 PoseStamped，若无返回 None。"""
        if len(self.pose_buffer) == 0:
            return None
        for ts, pose in reversed(self.pose_buffer):
            if ts <= target_time_sec:
                return pose
        return None

    def car_odom_cb(self, msg):
        self.car_pose_updated = True
        self.odom_time = msg.header.stamp
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)

    def drone_search_target_callback(self, msg):
        if msg.data !=None:
            self.drone_detect_start  = True

    def car_search_target_callback(self, msg):
        if msg.data !=None:
            self.car_detect_start  = True

    def drone_image_callback(self, msg):
        try:
            if self.drone_detect_start and self.drone_pose_updated:
                img_time_sec = msg.header.stamp.to_sec()
                matched_pose = self.get_pose_at_time(img_time_sec)
                if matched_pose is None:
                    rospy.logwarn(f"未找到与图像时间 {img_time_sec:.3f} 对应的无人机位姿")
                    return
                now_pose = matched_pose
                self.frame = self.br.imgmsg_to_cv2(msg, desired_encoding="bgr8")
                self.drone_yolo_detection(self.frame, now_pose)
                self.drone_pose_updated = False
        except Exception as e:
            rospy.logerr(f"图像处理失败: {e}")

    def car_image_callback(self, msg):
        try:
            if self.car_detect_start and self.car_pose_updated:
                now_pose = [self.x, self.y, self.yaw]
                frame = self.br.imgmsg_to_cv2(msg, desired_encoding="bgr8")
                self.car_yolo_detection(frame, now_pose)
                self.car_pose_updated = False
        except Exception as e:
            rospy.logerr(f"图像处理失败: {e}")
            
    def drone_yolo_detection(self, frame, now_pose):
        try:
            results = self.yolo_model(frame)
            if len(results) == 0 or len(results[0].boxes) == 0:
                rospy.logwarn("YOLO未检测到目标")
                return
            largest_box = None
            max_area = 0
            max_confidence = 0
            for box in results[0].boxes:
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                area = (x2 - x1) * (y2 - y1)
                confidence = box.conf[0].item()
                if area > max_area and confidence > max_confidence:
                    max_area = area
                    max_confidence = confidence
                    largest_box = [x1, y1, x2 - x1, y2 - y1]
            if largest_box:
                rospy.loginfo(f"YOLO检测到目标，置信度: {max_confidence}, 检测框: {largest_box}")
                confidence_threshold = 0.5
                if max_confidence >= confidence_threshold:
                    self.drone_detect(largest_box,now_pose)

        except Exception as e:
            rospy.logerr(f"YOLO检测失败: {e}")

    def car_yolo_detection(self, frame, now_pose):
        try:
            results = self.yolo_model(frame)
            if len(results) == 0 or len(results[0].boxes) == 0:
                rospy.logwarn("YOLO未检测到目标")
                return
            largest_box = None
            max_area = 0
            max_confidence = 0
            for box in results[0].boxes:
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                area = (x2 - x1) * (y2 - y1)
                confidence = box.conf[0].item()
                if area > max_area and confidence > max_confidence:
                    max_area = area
                    max_confidence = confidence
                    largest_box = [x1, y1, x2 - x1, y2 - y1]
            if largest_box:
                rospy.loginfo(f"YOLO检测到目标，置信度: {max_confidence}, 检测框: {largest_box}")
                confidence_threshold = 0.5
                if max_confidence >= confidence_threshold:
                    self.car_detect(largest_box,now_pose)

        except Exception as e:
            rospy.logerr(f"YOLO检测失败: {e}")

    def drone_detect(self , bbox, drone_position=PoseStamped()):
        """
        计算目标在世界坐标系中的位置，并发布检测结果
        :param bbox: 检测框 [x, y, width, height]
        :param drone_position: 无人机位置 [x, y, z, yaw]
        """
        q = drone_position.pose.orientation
        # 四元数转东北天欧拉角(r,p,y)
        # ENU: x-东, y-北, z-天
        qw, qx, qy, qz = q.w, q.x, q.y, q.z
        # 欧拉角公式(ENU)
        # roll (x轴)
        sinr_cosp = 2 * (qw * qx + qy * qz)
        cosr_cosp = 1 - 2 * (qx * qx + qy * qy)
        r_rad = math.atan2(sinr_cosp, cosr_cosp)
        # pitch (y轴)
        sinp = 2 * (qw * qy - qz * qx)
        if abs(sinp) >= 1:
            p_rad = math.copysign(math.pi / 2, sinp)
        else:
            p_rad = math.asin(sinp)
        # yaw (z轴)
        siny_cosp = 2 * (qw * qz + qx * qy)
        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
        y_rad = math.atan2(siny_cosp, cosy_cosp)
        # 同时保留度数用于发布，内部计算使用弧度
        r_deg, p_deg, y_deg = np.rad2deg([r_rad, p_rad, y_rad])
        self.goal_pose_converter = gaol2pose()  # 初始化目标点转换器
        tl = self.goal_pose_converter.Target_Vector(r_rad, p_rad, y_rad, 1, 60.0, 36.0, 1280, 720, bbox[0], bbox[0] + bbox[2],
                                                   bbox[1], bbox[1] + bbox[3])
        Target_position = self.goal_pose_converter.Target_Position([drone_position.pose.position.x, drone_position.pose.position.y, drone_position.pose.position.z - 0.05], tl)
        self.drone_detect_start = False
        self.drone_pose_updated = False
        tp = Float32MultiArray()
        tp.data = [Target_position[0], Target_position[1], Target_position[2], r_deg, p_deg, y_deg, drone_position.pose.position.x, drone_position.pose.position.y, drone_position.pose.position.z]
        self.drone_detect_target_pub.publish(tp)

    def car_detect(self , bbox, car_position=[0,0,0]):
        """
        计算目标在世界坐标系中的位置，并发布检测结果
        :param bbox: 检测框 [x, y, width, height]
        :param car_position: 小车位置 [x, y, yaw]
        """
        x, y, yaw = car_position
        self.goal_pose_converter = gaol2pose()  # 初始化目标点转换器
        tl =  self.goal_pose_converter.car_target_vector(0, 0, yaw, 1, 60.0, 36.0, 1280, 720, bbox[0],bbox[0] + bbox[2],
                                                bbox[1], bbox[1] + bbox[3])
        Target_position = [x, y, 0] + tl * 15.0
        self.car_detect_start = False
        self.car_pose_updated = False
        tp = Float32MultiArray()
        tp.data =  [Target_position[0],Target_position[1],Target_position[2],yaw,x,y]
        self.car_detect_target_pub.publish(tp)

def main():
    node = YoloWorldNode()
    rospy.spin()

if __name__ == '__main__':
    main()