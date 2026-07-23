# ==========================================================
# K230 + GC2093 + JD9852
# 左右分屏显示：原图 vs AHE（稳定版）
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

try:
    print("Starting Split-screen AHE Demo")

    # ================= 1. 初始化显示 =================
    Display.init(Display.JD9852, to_ide=True, osd_num=1)  # 分配 1 个 OSD 层

    # 打开 LCD 背光
    lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    # ================= 2. 初始化摄像头 =================
    sensor = Sensor()
    sensor.reset()
    time.sleep_ms(100)  # 等待摄像头稳定

    # ---------- 通道0：主视频流（左半屏原图） ----------
    sensor.set_framesize(width=LCD_W, height=LCD_H, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)
    bind_info = sensor.bind_info(chn=CAM_CHN_ID_0)
    Display.bind_layer(**bind_info, layer=Display.LAYER_VIDEO1)

    # ---------- 通道1：AHE 实验通道（右半屏） ----------
    sensor.set_framesize(width=HALF_W, height=LCD_H, chn=CAM_CHN_ID_1)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_1)

    # 启动摄像头
    sensor.run()

    # ================= 3. 主循环 =================
    while True:
        os.exitpoint()

        # ---------- 左半屏原图 ----------
        # 通道0自动显示在 VIDEO1 层，无需手动 show

        # ---------- 右半屏 AHE ----------
        img = sensor.snapshot(chn=CAM_CHN_ID_1)
        gray = img.to_grayscale(copy=True)         # 转灰度
        gray.histeq(adaptive=True, clip_limit=2)   # 自适应直方图均衡化
        result = gray.to_rgb565()                   # 转 RGB565 显示在 OSD 层

        Display.show_image(
            result,
            x=HALF_W,  # 右半屏
            y=0,
            layer=Display.LAYER_OSD1
        )

        # 内存回收
        img = None
        gray = None
        result = None
        gc.collect()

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
