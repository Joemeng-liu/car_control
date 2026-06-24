#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from geometry_msgs.msg import Twist
import sys
import termios
import tty
import select
import os

class KeyboardController:
    def __init__(self):
        rospy.init_node('keyboard_controller', anonymous=True)
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.rate = rospy.Rate(10)
        self.twist = Twist()
        self.running = True

        # 按键映射
        self.key_map = {
            'w': (1.0, 0.0),
            's': (-1.0, 0.0),
            'a': (0.0, 1.0),
            'd': (0.0, -1.0),
            ' ': (0.0, 0.0),
        }

        # 保存终端原始设置
        self.fd = sys.stdin.fileno()
        self.old_settings = termios.tcgetattr(self.fd)

    def setup_terminal(self):
        """设置终端为原始模式（一次性）"""
        tty.setraw(self.fd)

    def restore_terminal(self):
        """恢复终端设置"""
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)

    def get_key_nonblocking(self):
        """非阻塞读取一个字符"""
        if select.select([sys.stdin], [], [], 0) == ([sys.stdin], [], []):
            return sys.stdin.read(1)
        return None

    def run(self):
        try:
            self.setup_terminal()

            print("Keyboard Control for Robot Car")
            print("-------------------------------")
            print("Use WASD keys to control:")
            print("  W : Forward")
            print("  S : Backward")
            print("  A : Rotate Left")
            print("  D : Rotate Right")
            print("  Space : Stop")
            print("  Q : Quit")
            print("-------------------------------")

            while not rospy.is_shutdown() and self.running:
                key = self.get_key_nonblocking()
                if key is not None:
                    if key == 'q':
                        print("\nQuitting...")
                        self.running = False
                        break
                    elif key in self.key_map:
                        linear, angular = self.key_map[key]
                        self.twist.linear.x = linear
                        self.twist.angular.z = angular
                        print(f"\rKey: {key!r} -> linear={linear:.2f}, angular={angular:.2f}", end='', flush=True)
                    # 其他按键忽略（保持上次速度）

                # 发布速度指令
                self.pub.publish(self.twist)
                self.rate.sleep()

        finally:
            # 无论如何都恢复终端并停止
            self.restore_terminal()
            self.twist.linear.x = 0.0
            self.twist.angular.z = 0.0
            self.pub.publish(self.twist)
            rospy.loginfo("Stopped.")

if __name__ == '__main__':
    try:
        controller = KeyboardController()
        controller.run()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        print(f"Error: {e}")
        # 确保终端恢复
        try:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN,
                              termios.tcgetattr(sys.stdin.fileno()))
        except:
            pass