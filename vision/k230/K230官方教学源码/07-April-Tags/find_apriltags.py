# ============================================================
# K230 / CanMV RGB888 AprilTags Detection with LCD display
# ============================================================

import time, math, os, gc
from machine import Pin
from media.sensor import *
from media.display import *
from media.media import *

DETECT_WIDTH = 320
DETECT_HEIGHT = 240

# 支持的 AprilTag 家族
tag_families = 0
tag_families |= image.TAG16H5
tag_families |= image.TAG25H7
tag_families |= image.TAG25H9
tag_families |= image.TAG36H10
tag_families |= image.TAG36H11
tag_families |= image.ARTOOLKIT

def family_name(tag):
    if tag.family() == image.TAG16H5: return "TAG16H5"
    if tag.family() == image.TAG25H7: return "TAG25H7"
    if tag.family() == image.TAG25H9: return "TAG25H9"
    if tag.family() == image.TAG36H10: return "TAG36H10"
    if tag.family() == image.TAG36H11: return "TAG36H11"
    if tag.family() == image.ARTOOLKIT: return "ARTOOLKIT"

sensor = None
try:
    # 初始化摄像头
    sensor = Sensor(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.reset()
    sensor.set_framesize(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.set_pixformat(Sensor.GRAYSCALE)
    sensor.run()

    # 初始化板载 LCD
    Display.init(Display.JD9852, width=DETECT_WIDTH, height=DETECT_HEIGHT, to_ide=True)
    lcd_backlight = Pin(25, Pin.OUT, drive=7)
    lcd_backlight.value(1)

    fps = time.clock()
    print("AprilTags demo start... Ctrl+C to exit")

    while True:
        fps.tick()

        # 获取一帧图像
        img = sensor.snapshot()
        for tag in img.find_apriltags(families=tag_families):
            img.draw_rectangle([v for v in tag.rect()], color=(255, 0, 0))
            img.draw_cross(tag.cx(), tag.cy(), color=(0, 255, 0))
            print_args = (family_name(tag), tag.id(), (180 * tag.rotation()) / math.pi)
            print("Tag Family %s, Tag ID %d, rotation %f (degrees)" % print_args)

        # 显示在 LCD
        Display.show_image(img)
        gc.collect()
        print("FPS:", fps.fps())

except KeyboardInterrupt:
    print("User stop")
except BaseException as e:
    print("Exception:", e)
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
