#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
视觉大模型 API 配置文件
文件位置：
src/abot_vlm/scripts/API_KEY.py

作用：
1. 从环境变量读取 API Key
2. 从环境变量读取模型名称
3. 从环境变量读取接口地址
4. 避免把真实 Key 写死在代码里

使用方法：

临时设置：
export ARK_API_KEY="你的API_KEY"

可选设置模型：
export ARK_MODEL="doubao-1-5-vision-pro-32k-250115"

可选设置接口地址：
export ARK_BASE_URL="https://ark.cn-beijing.volces.com/api/v3"
"""

import os


# 火山引擎 / 豆包 API Key
ARK_API_KEY = os.getenv("ARK_API_KEY", "")


# 视觉大模型名称
ARK_MODEL = os.getenv(
    "ARK_MODEL",
    "doubao-1-5-vision-pro-32k-250115"
)


# OpenAI 兼容接口地址
ARK_BASE_URL = os.getenv(
    "ARK_BASE_URL",
    "https://ark.cn-beijing.volces.com/api/v3"
)


def has_api_key():
    """
    判断是否已经配置 API Key。
    """
    return ARK_API_KEY.strip() != ""


def get_api_key():
    """
    获取 API Key。
    如果没有配置，会返回空字符串。
    """
    return ARK_API_KEY


def get_model_name():
    """
    获取模型名称。
    """
    return ARK_MODEL


def get_base_url():
    """
    获取接口地址。
    """
    return ARK_BASE_URL


def mask_key(key):
    """
    隐藏 API Key 中间内容，避免打印泄露。
    """
    if not key:
        return "未配置"

    if len(key) <= 8:
        return "已配置，但长度较短，已隐藏"

    return key[:4] + "****" + key[-4:]


if __name__ == "__main__":
    print("ARK_API_KEY:", mask_key(ARK_API_KEY))
    print("ARK_MODEL:", ARK_MODEL)
    print("ARK_BASE_URL:", ARK_BASE_URL)

    if has_api_key():
        print("API Key 已配置。")
    else:
        print("API Key 未配置。请先执行：")
        print('export ARK_API_KEY="你的API_KEY"')