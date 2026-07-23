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

# 摄像头内参（可选，保持默认即可）
f_x = (2.8 / 3.984) * DETECT_WIDTH
f_y = (2.8 / 2.952) * DETECT_HEIGHT
c_x = DETECT_WIDTH * 0.5
c_y = DETECT_HEIGHT * 0.5

def degrees(radians):
    return (180 * radians) / math.pi

sensor = None

try:
    # 初始化摄像头
    sensor = Sensor(width=DETECT_WIDTH, height=DETECT_HEIGHT)
    sensor.reset()
    sensor.set_framesize(width=DETECT_WIDTH, height=DETECT_HEIGHT, crop=True)
    sensor.set_pixformat(Sensor.GRAYSCALE)
    sensor.run()

    # 初始化板载 LCD（JD9852）
    Display.init(Display.JD9852, width=DETECT_WIDTH, height=DETECT_HEIGHT, to_ide=True)
    lcd_backlight = Pin(25, Pin.OUT, drive=7)
    lcd_backlight.value(1)

    fps = time.clock()
    print("AprilTags demo start... Ctrl+C to exit")

    while True:
        fps.tick()
        os.exitpoint()  # 可安全退出

        img = sensor.snapshot()
        # 默认检测 TAG36H11
        for tag in img.find_apriltags(fx=f_x, fy=f_y, cx=c_x, cy=c_y):
            img.draw_rectangle([v for v in tag.rect()], color=(255, 0, 0))
            img.draw_cross(tag.cx(), tag.cy(), color=(0, 255, 0))

            print_args = (
                tag.x_translation(), tag.y_translation(), tag.z_translation(),
                degrees(tag.x_rotation()), degrees(tag.y_rotation()), degrees(tag.z_rotation())
            )
            print("Tx: %f, Ty: %f, Tz: %f, Rx: %f, Ry: %f, Rz: %f" % print_args)

        # 在 LCD 上显示结果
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
