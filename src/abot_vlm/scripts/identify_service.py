#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
地面自主巡航任务信息识别节点
文件位置：
src/abot_vlm/scripts/identify_service.py

功能：
1. 订阅 /task_image_trigger
2. 收到触发后，从摄像头话题获取当前图像
3. 调用视觉大模型识别任务信息图像中的任务点编号
4. 发布识别结果到 /task_id 和 /task_id_text

和主程序 nav_demo_ground.py 的对应关系：
nav_demo_ground.py 发布 /task_image_trigger
本文件发布 /task_id
nav_demo_ground.py 收到 /task_id 后导航到对应任务点
"""

import os
import re
import base64
import rospy
import cv2

from std_msgs.msg import String, Int32
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

try:
    from openai import OpenAI
except ImportError:
    OpenAI = None


class TaskImageIdentifier:
    def __init__(self):
        rospy.init_node("task_image_identifier", anonymous=False)

        # =========================
        # 1. 参数设置
        # =========================

        # 摄像头图像话题
        # 如果你的摄像头话题不是 /usb_cam/image_raw，
        # 就在 launch 里面改这个参数。
        self.image_topic = rospy.get_param("~image_topic", "/usb_cam/image_raw")

        # 火山引擎 / 豆包视觉模型配置
        # 不建议把 key 写死在代码里，建议在终端设置环境变量：
        # export ARK_API_KEY="你的API_KEY"
        self.api_key = os.getenv("ARK_API_KEY", "")
        self.model_name = os.getenv("ARK_MODEL", "doubao-1-5-vision-pro-32k-250115")

        # 火山引擎 OpenAI 兼容接口地址
        self.base_url = rospy.get_param(
            "~base_url",
            "https://ark.cn-beijing.volces.com/api/v3"
        )

        # 保存识别图片的位置，方便赛前调试
        self.save_dir = rospy.get_param(
            "~save_dir",
            "/tmp/craic_ground_images"
        )

        if not os.path.exists(self.save_dir):
            os.makedirs(self.save_dir)

        self.bridge = CvBridge()
        self.latest_image = None

        # =========================
        # 2. ROS 通信
        # =========================

        rospy.Subscriber(self.image_topic, Image, self.image_callback)
        rospy.Subscriber("/task_image_trigger", String, self.trigger_callback)

        self.task_id_pub = rospy.Publisher("/task_id", Int32, queue_size=10)
        self.task_text_pub = rospy.Publisher("/task_id_text", String, queue_size=10)

        # =========================
        # 3. 初始化视觉大模型客户端
        # =========================

        self.client = None

        if OpenAI is None:
            rospy.logwarn("没有安装 openai 库，无法调用视觉大模型。")
            rospy.logwarn("请执行：pip3 install openai")
        elif self.api_key == "":
            rospy.logwarn("没有读取到 ARK_API_KEY 环境变量，无法调用视觉大模型。")
            rospy.logwarn("请执行：export ARK_API_KEY='你的API_KEY'")
        else:
            self.client = OpenAI(
                api_key=self.api_key,
                base_url=self.base_url
            )
            rospy.loginfo("视觉大模型客户端初始化成功。")

        rospy.loginfo("任务信息识别节点启动完成。")
        rospy.loginfo("当前订阅摄像头话题：%s", self.image_topic)

    # ============================================================
    # 图像回调
    # ============================================================

    def image_callback(self, msg):
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            rospy.logerr("图像转换失败：%s", str(e))

    # ============================================================
    # 触发识别
    # ============================================================

    def trigger_callback(self, msg):
        rospy.loginfo("收到任务信息识别触发信号：%s", msg.data)

        if self.latest_image is None:
            rospy.logwarn("当前没有收到摄像头图像，无法识别。")
            return

        image = self.latest_image.copy()

        # 保存当前图片，方便你赛前检查识别图片是否清晰
        image_path = os.path.join(
            self.save_dir,
            "task_image_{}.jpg".format(rospy.Time.now().to_nsec())
        )
        cv2.imwrite(image_path, image)
        rospy.loginfo("已保存当前识别图像：%s", image_path)

        # 调用视觉识别
        result_text = self.call_vlm(image_path)

        if result_text is None:
            rospy.logwarn("视觉大模型没有返回有效结果。")
            return

        rospy.loginfo("视觉大模型原始返回：%s", result_text)

        task_id = self.extract_task_id(result_text)

        if task_id is None:
            rospy.logwarn("无法从结果中解析出 1-9 的任务点编号。")
            self.task_text_pub.publish(String(data=result_text))
            return

        rospy.loginfo("最终识别任务点编号：%d", task_id)

        self.task_id_pub.publish(Int32(data=task_id))
        self.task_text_pub.publish(String(data=str(task_id)))

    # ============================================================
    # 调用视觉大模型
    # ============================================================

    def call_vlm(self, image_path):
        if self.client is None:
            rospy.logerr("视觉大模型客户端未初始化，无法识别。")
            return None

        try:
            image_base64 = self.image_to_base64(image_path)

            prompt = """
你正在参加机器人任务挑战赛的地面自主巡航项目。

现在图片中可能包含一个任务信息图像。
请你只识别任务信息中指向的任务点编号。

任务点编号只可能是 1、2、3、4、5、6、7、8、9 中的一个。

要求：
1. 只返回一个阿拉伯数字。
2. 不要解释。
3. 不要输出“任务点”“编号”等文字。
4. 如果看不清，也尽量根据图片内容判断最可能的数字。
5. 最终输出必须是 1 到 9 中的一个数字。

示例：
如果图片表示 3 号任务点，只输出：
3
"""

            response = self.client.chat.completions.create(
                model=self.model_name,
                messages=[
                    {
                        "role": "user",
                        "content": [
                            {
                                "type": "text",
                                "text": prompt
                            },
                            {
                                "type": "image_url",
                                "image_url": {
                                    "url": "data:image/jpeg;base64,{}".format(image_base64)
                                }
                            }
                        ]
                    }
                ],
                temperature=0.0,
                max_tokens=20
            )

            result = response.choices[0].message.content
            return result

        except Exception as e:
            rospy.logerr("调用视觉大模型失败：%s", str(e))
            return None

    # ============================================================
    # 工具函数
    # ============================================================

    def image_to_base64(self, image_path):
        with open(image_path, "rb") as f:
            image_bytes = f.read()
        return base64.b64encode(image_bytes).decode("utf-8")

    def extract_task_id(self, text):
        if text is None:
            return None

        text = str(text).strip()

        # 优先匹配单独的 1-9
        match = re.search(r"[1-9]", text)

        if match:
            return int(match.group(0))

        return None

    def spin(self):
        rospy.spin()


if __name__ == "__main__":
    try:
        node = TaskImageIdentifier()
        node.spin()
    except rospy.ROSInterruptException:
        pass