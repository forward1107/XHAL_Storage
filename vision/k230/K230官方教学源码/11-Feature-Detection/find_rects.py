# Find Rects Example with JD9852 LCD + IDE
#
# Detect rectangles robustly using quad threshold detection
# Works well even with lens distortion or rounded rectangles

import time, os, gc
from machine import Pin
from media.sensor import *
from media.display import *
from media.media import *

# ---------- 屏幕尺寸 ----------
DISPLAY_WIDTH  = 320
DISPLAY_HEIGHT = 240

sensor = None

def camera_init():
    global sensor

    # 构造 Sensor 对象
    sensor = Sensor(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
    sensor.reset()
    # sensor.set_hmirror(False)
    # sensor.set_vflip(False)

    sensor.set_framesize(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)

    # 初始化 JD9852 LCD + IDE 显示
    Display.init(Display.JD9852, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)

    # 打开 LCD 背光
    lcd_bl = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_bl.value(1)

    # 启动摄像头
    sensor.run()

def camera_deinit():
    global sensor
    if sensor:
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)

def capture_picture():
    fps = time.clock()
    while True:
        fps.tick()
        try:
            os.exitpoint()
            global sensor
            img = sensor.snapshot()

            # threshold 用于过滤噪声和低对比度矩形
            for r in img.find_rects(threshold=10000):
                # 绘制矩形边界
                img.draw_rectangle([v for v in r.rect()], color=(255, 0, 0))
                # 绘制矩形角点
                for p in r.corners():
                    img.draw_circle(p[0], p[1], 5, color=(0, 255, 0))
                print(r)  # 输出矩形信息

            # 绘制结果到屏幕
            Display.show_image(img)
            img = None

            gc.collect()
            print(fps.fps())
        except KeyboardInterrupt:
            print("user stop")
            break
        except BaseException as e:
            import sys
            sys.print_exception(e)
            break

def main():
    os.exitpoint(os.EXITPOINT_ENABLE)
    camera_is_init = False
    try:
        print("camera init")
        camera_init()
        camera_is_init = True
        print("camera capture")
        capture_picture()
    finally:
        if camera_is_init:
            print("camera deinit")
            camera_deinit()

if __name__ == "__main__":
    main()
