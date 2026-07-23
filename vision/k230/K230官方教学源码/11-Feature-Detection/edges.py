'''
JD9852 LCD + IDE Canny Edge Detection
分辨率：320x240
'''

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
    sensor.set_pixformat(Sensor.GRAYSCALE)

    # 初始化 JD9852 LCD + IDE 显示
    Display.init(
        Display.JD9852,
        width=DISPLAY_WIDTH,
        height=DISPLAY_HEIGHT,
        to_ide=True
    )

    # LCD 背光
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

def capture_edges():
    fps = time.clock()
    while True:
        fps.tick()
        try:
            os.exitpoint()
            global sensor
            img = sensor.snapshot()
            # Canny 边缘检测
            img.find_edges(image.EDGE_CANNY, threshold=(50, 80))
            Display.show_image(img)

            del img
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
        camera_init()
        camera_is_init = True
        capture_edges()
    finally:
        if camera_is_init:
            camera_deinit()

if __name__ == "__main__":
    main()
