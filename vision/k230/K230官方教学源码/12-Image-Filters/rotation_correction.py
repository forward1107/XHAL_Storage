# ==========================================================
# K230 + GC2093 + JD9852
# 左右分屏显示：原图 vs Rotation Correction
# ==========================================================

import time, os, gc
from machine import Pin
from media.sensor import *
from media.display import *
from media.media import *

LCD_W = 320
LCD_H = 240
HALF_W = LCD_W // 2

# Degrees per frame to rotation by...
X_ROTATION_DEGREE_RATE = 5
Y_ROTATION_DEGREE_RATE = 0.5
Z_ROTATION_DEGREE_RATE = 0
X_OFFSET = 0
Y_OFFSET = 0

ZOOM_AMOUNT = 1      # Lower zooms out - Higher zooms in
FOV_WINDOW = 60      # Field-of-view of scene window in 3D space

sensor = None

try:
    print("Split-screen Rotation Correction Demo")

    # ================= 1. 初始化显示 =================
    Display.init(Display.JD9852, to_ide=True, osd_num=1)

    # 打开 LCD 背光
    lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    # ================= 2. 初始化摄像头 =================
    sensor = Sensor()
    sensor.reset()
    time.sleep_ms(100)

    # 通道0：主视频流，YUV420SP，显示原图
    sensor.set_framesize(width=LCD_W, height=LCD_H, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)
    bind_info = sensor.bind_info(chn=CAM_CHN_ID_0)
    Display.bind_layer(**bind_info, layer=Display.LAYER_VIDEO1)

    # 通道1：用于旋转校正显示，RGB565
    sensor.set_framesize(width=LCD_W, height=LCD_H, chn=CAM_CHN_ID_1)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_1)

    sensor.run()

    # ================= 3. 主循环 =================
    x_rot_counter = 0
    y_rot_counter = 0
    z_rot_counter = 0
    fps = time.clock()
    while True:
        fps.tick()
        os.exitpoint()

        # ---- 左半屏：原图 ----
        img0 = sensor.snapshot(chn=CAM_CHN_ID_0)
        # VIDEO1 层已绑定，直接显示原图

        # ---- 右半屏：旋转校正 ----
        img1 = sensor.snapshot(chn=CAM_CHN_ID_1)
        img1.rotation_corr(x_rotation=x_rot_counter,
                           y_rotation=y_rot_counter,
                           z_rotation=z_rot_counter,
                           x_translation=X_OFFSET,
                           y_translation=Y_OFFSET,
                           zoom=ZOOM_AMOUNT,
                           fov=FOV_WINDOW)
        Display.show_image(img1, x=HALF_W, y=0, layer=Display.LAYER_OSD1)

        # 更新旋转计数
        x_rot_counter += X_ROTATION_DEGREE_RATE
        y_rot_counter += Y_ROTATION_DEGREE_RATE
        z_rot_counter += Z_ROTATION_DEGREE_RATE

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
