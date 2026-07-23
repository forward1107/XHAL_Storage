# Find Lines Example with JD9852 LCD + IDE
#
# This example shows off how to find lines in the image.
# Uses Hough Transform via find_lines()

import time, os, gc
from machine import Pin
from media.sensor import *
from media.display import *
from media.media import *

# ---------- 屏幕尺寸 ----------
DISPLAY_WIDTH  = 320
DISPLAY_HEIGHT = 240

# 检测线条的角度范围
min_degree = 0
max_degree = 179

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

            # 查找图像中的线条
            # threshold 控制线条强度，theta_margin 和 rho_margin 控制合并相似线条
            for l in img.find_lines(threshold=1000, theta_margin=25, rho_margin=25):
                if min_degree <= l.theta() <= max_degree:
                    img.draw_line([v for v in l.line()], color=(255, 0, 0))
                    print(l)  # 打印线条信息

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
