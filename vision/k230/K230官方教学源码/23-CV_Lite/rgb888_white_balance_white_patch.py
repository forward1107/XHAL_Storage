import time, os, sys, gc
from machine import Pin
from media.sensor import *   # 摄像头接口
from media.display import *  # 显示接口
from media.media import *    # 媒体资源管理器
import _thread
import cv_lite                 # cv_lite扩展模块（包含白平衡接口）
import ulab.numpy as np

# -------------------------------
# 图像尺寸设置 / Image resolution
# -------------------------------
# -------------------------------
image_shape = [240, 320]
# -------------------------------
# -------------------------------
sensor = Sensor(id=2, width=320, height=240,fps=90)
sensor.reset()
sensor.set_framesize(width=320, height=240)
sensor.set_pixformat(Sensor.RGB888)  # 设置像素格式为 RGB888 / Set pixel format to RGB888

# --------------------------------------
# 初始化显示模块（IDE 虚拟显示模式）
# Initialize display (IDE virtual mode)
# --------------------------------------
lcd_backlight = Pin(25,Pin.OUT, pull=Pin.PULL_NONE, drive=7)
lcd_backlight.value(1)
Display.init(Display.JD9852, width=320, height=240, to_ide=True, quality=50)
# -------------------------------
# 初始化媒体资源管理器 / Init media manager
# -------------------------------

sensor.run()

# 启动帧率计时器
clock = time.clock()

while True:
    clock.tick()

    # 拍摄一帧图像
    img = sensor.snapshot()
    img_np = img.to_numpy_ref()  # RGB888 原始图像（ulab ndarray）

    # 调用 cv_lite 扩展模块进行灰度世界白平衡（可调节强度）
    balanced_np = cv_lite.rgb888_white_balance_white_patch(image_shape, img_np)

    # 构造 RGB888 显示图像
    img_out = image.Image(image_shape[1], image_shape[0], image.RGB888,
                          alloc=image.ALLOC_REF, data=balanced_np)

    # 显示图像
    Display.show_image(img_out)

    # 清理并打印帧率
    gc.collect()
    print("white patch wb fast:", clock.fps())

# 释放资源
sensor.stop()
Display.deinit()
os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
time.sleep_ms(100)

