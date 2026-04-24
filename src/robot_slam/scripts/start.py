#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
地面自主巡航语音启动节点
文件位置：
src/robot_slam/scripts/start.py

功能：
1. 启动热词检测
2. 检测到唤醒词后，发布 /start_mission
3. 主程序 nav_demo_ground.py 收到 /start_mission 后开始比赛流程

注意：
比赛中的“比赛开始”播报由 nav_demo_ground.py 执行。
这个文件只负责唤醒和发开始信号。
"""

import os
import sys
import signal
import rospy

from std_msgs.msg import String

import decoder


class VoiceStartNode:
    def __init__(self):
        rospy.init_node("voice_start_node", anonymous=False)

        # =========================
        # 1. 路径参数
        # =========================

        # 默认唤醒词模型路径
        # 你的原代码里写死为：
        # /home/abot/demo/src/robot_slam/resources/models/start.pmdl
        #
        # 这里改成可配置，避免换电脑后路径失效。
        default_model_path = os.path.expanduser(
            "~/catkin_ws/src/robot_slam/resources/models/start.pmdl"
        )

        self.model_path = rospy.get_param("~model_path", default_model_path)

        # 唤醒灵敏度
        self.sensitivity = rospy.get_param("~sensitivity", 0.60)

        # 是否在唤醒成功后播放本地音频
        # 如果你的 decoder.play_audio_file() 播放的是“比赛开始”，
        # 这里也可以打开。
        #
        # 但是为了避免和 nav_demo_ground.py 的“比赛开始”重复，
        # 默认设为 False。
        self.play_audio_after_wakeup = rospy.get_param("~play_audio_after_wakeup", False)

        # =========================
        # 2. 发布器
        # =========================

        # 沿用你原来的消息格式：std_msgs/String，内容为 "start"
        self.start_pub = rospy.Publisher(
            "/start_mission",
            String,
            queue_size=10,
            latch=True
        )

        # 同时保留参数 start=True，兼容你旧代码里可能用到的逻辑
        rospy.set_param("start", False)

        self.interrupted = False
        self.detector = None

        signal.signal(signal.SIGINT, self.signal_handler)

        rospy.loginfo("语音启动节点初始化完成。")
        rospy.loginfo("唤醒模型路径：%s", self.model_path)
        rospy.loginfo("唤醒灵敏度：%.2f", self.sensitivity)

    # ============================================================
    # 中断处理
    # ============================================================

    def signal_handler(self, sig, frame):
        self.interrupted = True
        rospy.loginfo("收到退出信号，正在关闭语音启动节点。")

    def interrupt_callback(self):
        return self.interrupted or rospy.is_shutdown()

    # ============================================================
    # 唤醒成功后的回调
    # ============================================================

    def detected_callback(self):
        rospy.loginfo("语音唤醒成功。")

        # 可选：播放本地唤醒成功音频
        if self.play_audio_after_wakeup:
            try:
                decoder.play_audio_file()
            except Exception as e:
                rospy.logwarn("播放唤醒音频失败：%s", str(e))

        # 设置 ROS 参数，兼容旧逻辑
        rospy.set_param("start", True)

        # 连续发布几次，避免主程序刚启动时漏接
        for i in range(5):
            self.start_pub.publish(String(data="start"))
            rospy.sleep(0.2)

        rospy.loginfo("已发布 /start_mission: start")
        rospy.loginfo("主程序 nav_demo_ground.py 应该开始执行比赛流程。")

        # 唤醒成功后关闭热词检测，避免重复启动
        self.shutdown_detector()

        rospy.signal_shutdown("语音唤醒完成，启动信号已发布。")

    # ============================================================
    # 启动热词检测
    # ============================================================

    def run(self):
        if not os.path.exists(self.model_path):
            rospy.logerr("找不到唤醒词模型文件：%s", self.model_path)
            rospy.logerr("请检查 start.pmdl 是否存在，或在 launch 中传入 model_path。")
            return

        try:
            self.detector = decoder.HotwordDetector(
                self.model_path,
                sensitivity=self.sensitivity
            )

            rospy.loginfo("开始监听语音唤醒词...")
            rospy.loginfo("按 Ctrl+C 可以退出。")

            self.detector.start(
                detected_callback=self.detected_callback,
                interrupt_check=self.interrupt_callback,
                sleep_time=0.03
            )

        except Exception as e:
            rospy.logerr("语音唤醒节点运行失败：%s", str(e))

        finally:
            self.shutdown_detector()

    def shutdown_detector(self):
        try:
            if self.detector is not None:
                self.detector.terminate()
                self.detector = None
                rospy.loginfo("热词检测器已关闭。")
        except Exception as e:
            rospy.logwarn("关闭热词检测器时出现问题：%s", str(e))


if __name__ == "__main__":
    node = VoiceStartNode()
    node.run()