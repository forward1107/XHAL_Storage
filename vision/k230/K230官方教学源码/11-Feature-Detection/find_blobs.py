# Find Blobs Example with JD9852 LCD + IDE
#
# This example shows off how to find blobs in the image.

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

            # 选择颜色阈值 (Red)
            thresholds = [[0, 80, 40, 80, 10, 80]]      # red
            # thresholds = [[0, 80, -120, -10, 0, 30]]    # green
            # thresholds = [[0, 80, 30, 100, -120, -60]]  # blue

            # 查找所有 blobs 并绘制矩形
            blobs = img.find_blobs(thresholds, pixels_threshold=500)
            for blob in blobs:
                img.draw_rectangle(blob[0], blob[1], blob[2], blob[3], color=(255, 255, 0))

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
