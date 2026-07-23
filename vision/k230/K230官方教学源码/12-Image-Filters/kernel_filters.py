# ==========================================================
# K230 + GC2093 + JD9852
# 左右分屏显示：原图 vs Kernel Filtering
# ==========================================================

import time, os, gc
from machine import Pin
from media.sensor import *
from media.display import *
from media.media import *

LCD_W = 320
LCD_H = 240
HALF_W = LCD_W // 2

# 卷积核配置
kernel_size = 1  # 3x3==1, 5x5==2, 7x7==3
kernel = [-2, -1,  0,
          -1,  1,  1,
           0,  1,  2]

sensor = None

try:
    print("Split-screen Kernel Filtering Demo")

    # ================= 1. 初始化显示 =================
    Display.init(Display.JD9852, to_ide=True, osd_num=1)

    # 打开 LCD 背光
    lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    # ================= 2. 初始化摄像头 =================
    sensor = Sensor()
    sensor.reset()
    time.sleep_ms(100)

    # 通道0：主视频流，YUV420SP，320x240
    sensor.set_framesize(width=LCD_W, height=LCD_H, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)
    bind_info = sensor.bind_info(chn=CAM_CHN_ID_0)
    Display.bind_layer(**bind_info, layer=Display.LAYER_VIDEO1)

    # 通道1：用于卷积核滤波显示，GRAYSCALE -> RGB565
    sensor.set_framesize(width=LCD_W, height=LCD_H, chn=CAM_CHN_ID_1)
    sensor.set_pixformat(Sensor.GRAYSCALE, chn=CAM_CHN_ID_1)

    sensor.run()

    # ================= 3. 主循环 =================
    fps = time.clock()
    while True:
        fps.tick()
        os.exitpoint()

        # ---- 左半屏：原图 ----
        img0 = sensor.snapshot(chn=CAM_CHN_ID_0)
        # VIDEO1 层已绑定，直接显示原图

        # ---- 右半屏：卷积核滤波 ----
        img1 = sensor.snapshot(chn=CAM_CHN_ID_1)
        img1.morph(kernel_size, kernel)   # 卷积核滤波
        img1 = img1.to_rgb565()            # 转为 RGB565 显示在 OSD1 层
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
