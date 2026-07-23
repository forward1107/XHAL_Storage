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
    print("Starting K230 Gaussian Blur Demo")

    # 初始化显示，分配 1 个 OSD 层
    Display.init(Display.JD9852, to_ide=True, osd_num=1)

    # 打开 LCD 背光
    lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    # 初始化摄像头
    sensor = Sensor()
    sensor.reset()
    time.sleep_ms(100)

    # 通道0：320x240 YUV420SP
    sensor.set_framesize(width=LCD_W, height=LCD_H, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)
    bind_info = sensor.bind_info(chn=CAM_CHN_ID_0)
    Display.bind_layer(**bind_info, layer=Display.LAYER_VIDEO1)

    # 通道1：RGB565，供高斯模糊显示
    sensor.set_framesize(width=LCD_W, height=LCD_H, chn=CAM_CHN_ID_1)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_1)

    sensor.run()

    while True:
        os.exitpoint()

        # 通道0原图显示左半屏
        img0 = sensor.snapshot(chn=CAM_CHN_ID_0)
        # 直接VIDEO1显示，无需额外操作

        # 通道1处理高斯模糊显示右半屏
        img1 = sensor.snapshot(chn=CAM_CHN_ID_1)
        img1.gaussian(1)
        # 显示在 OSD1，右半屏
        Display.show_image(img1, x=HALF_W, y=0, layer=Display.LAYER_OSD1)

        # 内存管理
        img0 = None
        img1 = None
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
