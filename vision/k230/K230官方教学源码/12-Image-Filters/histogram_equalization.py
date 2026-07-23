# ==========================================================
# K230 + GC2093 + JD9852
# 左右分屏显示：原图(YUV420SP) vs 直方图均衡化(RGB565)
# ==========================================================

import time, os, gc
from machine import Pin
from media.sensor import *
from media.display import *
from media.media import *

LCD_W = 320
LCD_H = 240
HALF_W = LCD_W // 2

sensor = None

try:
    print("Split-screen Histogram Equalization Demo")

    # ================= 1. 初始化显示 =================
    Display.init(Display.JD9852, to_ide=True, osd_num=1)

    # 打开 LCD 背光
    lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    # ================= 2. 初始化摄像头 =================
    sensor = Sensor()
    sensor.reset()
    time.sleep_ms(100)  # 等待摄像头稳定

    # ---------- 通道0：原图显示左半屏 ----------
    sensor.set_framesize(width=LCD_W, height=LCD_H, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)  # VIDEO 层只支持 YUV
    bind_info = sensor.bind_info(chn=CAM_CHN_ID_0)
    Display.bind_layer(**bind_info, layer=Display.LAYER_VIDEO1)

    # ---------- 通道1：处理直方图均衡化，右半屏 ----------
    sensor.set_framesize(width=LCD_W, height=LCD_H, chn=CAM_CHN_ID_1)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_1)

    sensor.run()

    # ================= 3. 主循环 =================
    fps = time.clock()
    while True:
        fps.tick()
        os.exitpoint()

        # ---- 左半屏原图：VIDEO1 层已绑定 ----
        img0 = sensor.snapshot(chn=CAM_CHN_ID_0)

        # ---- 右半屏直方图均衡化 ----
        img1 = sensor.snapshot(chn=CAM_CHN_ID_1)
        img1.histeq()  # 直方图均衡化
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
