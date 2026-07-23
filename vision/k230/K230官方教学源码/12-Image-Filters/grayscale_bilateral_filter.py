# ==========================================================
# K230 + GC2093 + JD9852
# 左右分屏显示：原图 vs 灰度双边滤波（IDE + LCD）
# ==========================================================

import time, os, gc
from machine import Pin
from media.sensor import *
from media.display import *
from media.media import *
import image

LCD_W = 320
LCD_H = 240
HALF_W = LCD_W // 2

sensor = None

try:
    print("Split-screen Grayscale Bilateral Filter Demo")

    # ================= 1. 初始化显示 =================
    Display.init(Display.JD9852, to_ide=True, osd_num=1)

    # 打开 LCD 背光
    lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    # ================= 2. 初始化摄像头 =================
    sensor = Sensor()
    sensor.reset()
    time.sleep_ms(100)  # 等待摄像头稳定

    # 通道0：左半屏显示原图，灰度 320x240
    sensor.set_framesize(width=LCD_W, height=LCD_H, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.GRAYSCALE, chn=CAM_CHN_ID_0)
    bind_info = sensor.bind_info(chn=CAM_CHN_ID_0)
    Display.bind_layer(**bind_info, layer=Display.LAYER_VIDEO1)

    # 通道1：右半屏显示双边滤波处理结果，灰度 320x240
    sensor.set_framesize(width=LCD_W, height=LCD_H, chn=CAM_CHN_ID_1)
    sensor.set_pixformat(Sensor.GRAYSCALE, chn=CAM_CHN_ID_1)

    # 启动摄像头
    sensor.run()

    # ================= 3. 主循环 =================
    fps = time.clock()
    while True:
        fps.tick()
        os.exitpoint()

        # ---- 左半屏：原图 ----
        img0 = sensor.snapshot(chn=CAM_CHN_ID_0)
        # VIDEO1 层已绑定，无需额外显示

        # ---- 右半屏：灰度双边滤波 ----
        img1 = sensor.snapshot(chn=CAM_CHN_ID_1)
        # 双边滤波处理
        img1.bilateral(3, color_sigma=0.1, space_sigma=1)
        # 显示在右半屏 OSD1 层
        Display.show_image(img1, x=HALF_W, y=0, layer=Display.LAYER_OSD1)

        # 内存回收
        img0 = None
        img1 = None
        gc.collect()

        print(fps.fps())

except KeyboardInterrupt:
    print("User stopped")

except Exception as e:
    print("Exception:", e)

finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
