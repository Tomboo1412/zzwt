#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
地面自主巡航主程序
文件位置：
src/robot_slam/scripts/nav_demo_ground.py

功能：
1. 等待语音唤醒信号 /start_mission
2. 播报“比赛开始”
3. 依次到 4 个任务信息图像观察点
4. 每到一个观察点，停车、触发识别、播报识别结果
5. 根据识别结果导航到对应任务点
6. 每到一个任务点，停车并播报
7. 最后进入终点并播报“比赛结束”

注意：
本代码先把主流程搭起来。
具体坐标下一步会在 multi_goal.launch 里配置。
"""

import math
import re
import rospy
import actionlib

from std_msgs.msg import String, Bool, Int32
from geometry_msgs.msg import Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from actionlib_msgs.msg import GoalStatus
from tf.transformations import quaternion_from_euler


class GroundCruiseMission:
    def __init__(self):
        rospy.init_node("ground_cruise_mission", anonymous=False)

        # =========================
        # 1. 读取 multi_goal.launch 传进来的坐标
        # =========================
        goal_x_str = rospy.get_param("~goalListX", "")
        goal_y_str = rospy.get_param("~goalListY", "")
        goal_yaw_str = rospy.get_param("~goalListYaw", "")

        self.goals = self.parse_goals(goal_x_str, goal_y_str, goal_yaw_str)

        if len(self.goals) < 14:
            rospy.logwarn("目标点数量较少，请确认 multi_goal.launch 里是否配置了观察点、任务点和终点。")

        # =========================
        # 2. 坐标索引约定
        # =========================
        # 下面只是“索引约定”，具体坐标下一步在 multi_goal.launch 里填。
        #
        # 0 - 3：四个任务信息图像观察点
        # 4 - 12：九个任务点，对应任务点 1 - 9
        # 13：终点
        #
        # 举例：
        # 识别到任务点 1，就去 self.goals[4]
        # 识别到任务点 9，就去 self.goals[12]
        self.scan_goal_indices = [0, 1, 2, 3]
        self.task_goal_start_index = 4
        self.finish_goal_index = 13

        # =========================
        # 3. ROS 通信
        # =========================

        # 底盘速度控制，用于播报前强制停车
        self.cmd_vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)

        # 语音播报话题
        # 你的解析 PDF 里示例用的是 /voiceWords，这里沿用这个话题
        self.voice_pub = rospy.Publisher("/voiceWords", String, queue_size=10)

        # 触发视觉识别的话题
        # 后面第二步改 identify_service.py 时，让识别节点订阅这个话题即可
        self.photo_trigger_pub = rospy.Publisher("/task_image_trigger", String, queue_size=10)

        # 语音启动信号
        # start.py 唤醒后应该发布 /start_mission
        self.start_mission = False
        rospy.Subscriber("/start_mission", Bool, self.start_callback)
        rospy.Subscriber("/start_mission", String, self.start_string_callback)

        # 视觉识别结果
        # 后面 identify_service.py 识别出任务点编号后，发布到 /task_id
        self.latest_task_id = None
        rospy.Subscriber("/task_id", Int32, self.task_id_callback)
        rospy.Subscriber("/task_id_text", String, self.task_id_text_callback)

        # move_base 客户端
        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)

        rospy.loginfo("等待 move_base 服务启动...")
        self.move_base.wait_for_server()
        rospy.loginfo("move_base 已连接，地面自主巡航主程序初始化完成。")

    # ============================================================
    # 参数解析
    # ============================================================

    def parse_goals(self, x_str, y_str, yaw_str):
        x_list = self.parse_float_list(x_str)
        y_list = self.parse_float_list(y_str)
        yaw_list = self.parse_float_list(yaw_str)

        min_len = min(len(x_list), len(y_list), len(yaw_list))

        if min_len == 0:
            rospy.logerr("没有读取到有效目标点，请检查 multi_goal.launch。")
            return []

        if not (len(x_list) == len(y_list) == len(yaw_list)):
            rospy.logwarn(
                "goalListX、goalListY、goalListYaw 数量不一致，将按最短列表读取。"
            )

        goals = []
        for i in range(min_len):
            goals.append({
                "x": x_list[i],
                "y": y_list[i],
                "yaw": yaw_list[i]
            })

        rospy.loginfo("成功读取 %d 个目标点。", len(goals))
        return goals

    def parse_float_list(self, text):
        text = text.replace("，", ",")
        result = []

        for item in text.split(","):
            item = item.strip()
            if item == "":
                continue
            try:
                result.append(float(item))
            except ValueError:
                rospy.logwarn("无法解析目标点参数：%s", item)

        return result

    # ============================================================
    # 回调函数
    # ============================================================

    def start_callback(self, msg):
        if msg.data:
            self.start_mission = True
            rospy.loginfo("收到 Bool 类型启动信号。")

    def start_string_callback(self, msg):
        if msg.data:
            self.start_mission = True
            rospy.loginfo("收到 String 类型启动信号：%s", msg.data)

    def task_id_callback(self, msg):
        if 1 <= msg.data <= 9:
            self.latest_task_id = int(msg.data)
            rospy.loginfo("收到任务点编号：%d", self.latest_task_id)
        else:
            rospy.logwarn("收到非法任务点编号：%d", msg.data)

    def task_id_text_callback(self, msg):
        task_id = self.extract_task_id(msg.data)
        if task_id is not None:
            self.latest_task_id = task_id
            rospy.loginfo("从文本中解析到任务点编号：%d", self.latest_task_id)
        else:
            rospy.logwarn("无法从识别文本中解析任务点编号：%s", msg.data)

    # ============================================================
    # 基础动作
    # ============================================================

    def stop_robot(self, stop_time=1.0):
        twist = Twist()

        rate = rospy.Rate(10)
        end_time = rospy.Time.now() + rospy.Duration(stop_time)

        while rospy.Time.now() < end_time and not rospy.is_shutdown():
            self.cmd_vel_pub.publish(twist)
            rate.sleep()

    def speak(self, text, wait_time=2.5):
        # 比赛要求语音播报时机器人静止，所以播报前先停车
        self.stop_robot(1.0)

        rospy.loginfo("语音播报：%s", text)
        self.voice_pub.publish(String(data=text))

        rospy.sleep(wait_time)

        # 播报后再停一下，防止刚播报就动
        self.stop_robot(0.5)

    def goto_goal(self, goal, timeout=60.0):
        if goal is None:
            rospy.logerr("目标点为空，无法导航。")
            return False

        move_goal = MoveBaseGoal()
        move_goal.target_pose.header.frame_id = "map"
        move_goal.target_pose.header.stamp = rospy.Time.now()

        move_goal.target_pose.pose.position.x = goal["x"]
        move_goal.target_pose.pose.position.y = goal["y"]
        move_goal.target_pose.pose.position.z = 0.0

        yaw_rad = math.radians(goal["yaw"])
        q = quaternion_from_euler(0.0, 0.0, yaw_rad)

        move_goal.target_pose.pose.orientation.x = q[0]
        move_goal.target_pose.pose.orientation.y = q[1]
        move_goal.target_pose.pose.orientation.z = q[2]
        move_goal.target_pose.pose.orientation.w = q[3]

        rospy.loginfo(
            "开始导航到目标点：x=%.3f, y=%.3f, yaw=%.1f",
            goal["x"], goal["y"], goal["yaw"]
        )

        self.move_base.send_goal(move_goal)

        finished = self.move_base.wait_for_result(rospy.Duration(timeout))

        if not finished:
            rospy.logwarn("导航超时，取消当前目标。")
            self.move_base.cancel_goal()
            self.stop_robot()
            return False

        state = self.move_base.get_state()

        if state == GoalStatus.SUCCEEDED:
            rospy.loginfo("导航成功。")
            self.stop_robot()
            return True

        rospy.logwarn("导航失败，状态码：%s", state)
        self.stop_robot()
        return False

    # ============================================================
    # 识别相关
    # ============================================================

    def trigger_recognition(self, scan_index):
        self.latest_task_id = None

        msg = "scan_%d" % scan_index
        rospy.loginfo("触发第 %d 个任务信息图像识别。", scan_index + 1)

        # 连续发布几次，避免识别节点漏收
        for _ in range(3):
            self.photo_trigger_pub.publish(String(data=msg))
            rospy.sleep(0.3)

    def wait_recognition_result(self, timeout=10.0):
        start_time = rospy.Time.now()
        rate = rospy.Rate(10)

        while not rospy.is_shutdown():
            if self.latest_task_id is not None:
                return self.latest_task_id

            if (rospy.Time.now() - start_time).to_sec() > timeout:
                return None

            rate.sleep()

    def extract_task_id(self, text):
        if text is None:
            return None

        text = str(text)

        # 优先匹配 1-9
        match = re.search(r"[1-9]", text)

        if match:
            return int(match.group(0))

        return None

    # ============================================================
    # 比赛主流程
    # ============================================================

    def wait_for_start(self):
        rospy.loginfo("等待语音唤醒信号 /start_mission ...")

        rate = rospy.Rate(10)

        while not rospy.is_shutdown() and not self.start_mission:
            rate.sleep()

        rospy.loginfo("收到启动信号，准备开始比赛。")

    def scan_task_images(self):
        task_ids = []

        for i, goal_index in enumerate(self.scan_goal_indices):
            if goal_index >= len(self.goals):
                rospy.logerr("观察点索引 %d 超出目标点列表范围。", goal_index)
                continue

            self.speak("前往第%d个任务信息识别点" % (i + 1), wait_time=1.5)

            ok = self.goto_goal(self.goals[goal_index], timeout=60.0)

            if not ok:
                self.speak("第%d个任务信息识别点导航失败" % (i + 1), wait_time=2.0)
                continue

            self.stop_robot(1.0)

            # 最多重试 3 次识别
            task_id = None
            for retry in range(3):
                self.trigger_recognition(i)
                task_id = self.wait_recognition_result(timeout=10.0)

                if task_id is not None:
                    break

                rospy.logwarn("第 %d 个任务信息第 %d 次识别失败。", i + 1, retry + 1)
                self.speak("第%d个任务信息识别失败，重新识别" % (i + 1), wait_time=2.0)

            if task_id is None:
                self.speak("第%d个任务信息识别失败" % (i + 1), wait_time=2.0)
                continue

            task_ids.append(task_id)
            self.speak("识别到第%d个任务信息，目标为%d号任务点" % (i + 1, task_id), wait_time=3.0)

        return task_ids

    def go_task_points(self, task_ids):
        if not task_ids:
            rospy.logerr("没有有效任务点，无法继续执行。")
            self.speak("没有识别到有效任务点，任务停止", wait_time=3.0)
            return

        for task_id in task_ids:
            goal_index = self.task_goal_start_index + task_id - 1

            if goal_index >= len(self.goals):
                rospy.logerr("任务点 %d 对应的坐标索引 %d 不存在。", task_id, goal_index)
                self.speak("%d号任务点坐标不存在" % task_id, wait_time=2.0)
                continue

            self.speak("前往%d号任务点" % task_id, wait_time=1.5)

            ok = self.goto_goal(self.goals[goal_index], timeout=60.0)

            if ok:
                self.speak("已到达%d号任务点" % task_id, wait_time=3.0)
            else:
                self.speak("%d号任务点导航失败" % task_id, wait_time=2.0)

    def go_finish(self):
        if self.finish_goal_index >= len(self.goals):
            rospy.logerr("终点坐标索引不存在。")
            self.speak("终点坐标不存在，任务结束", wait_time=3.0)
            return

        self.speak("前往终点", wait_time=1.5)

        ok = self.goto_goal(self.goals[self.finish_goal_index], timeout=60.0)

        if ok:
            self.speak("已到达终点，比赛结束", wait_time=4.0)
        else:
            self.speak("终点导航失败，比赛结束", wait_time=3.0)

    def run(self):
        self.wait_for_start()

        self.speak("比赛开始", wait_time=3.0)

        task_ids = self.scan_task_images()

        rospy.loginfo("识别到的任务点顺序：%s", task_ids)

        self.go_task_points(task_ids)

        self.go_finish()


if __name__ == "__main__":
    try:
        mission = GroundCruiseMission()
        mission.run()
    except rospy.ROSInterruptException:
        pass