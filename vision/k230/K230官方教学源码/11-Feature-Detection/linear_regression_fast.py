# Fast Linear Regression Example for JD9852 LCD + IDE
#
# Visualize linear regression of a ROI on live camera feed.

import time, os, gc
from machine import Pin
from media.sensor import *
from media.display import *
from media.media import *

# ---------- 屏幕尺寸 ----------
DISPLAY_WIDTH  = 320
DISPLAY_HEIGHT = 240

# ---------- 阈值和二值化选项 ----------
THRESHOLD = (0, 100)       # 灰度阈值，用于检测暗物体
BINARY_VISIBLE = True       # 是否显示二值化结果

sensor = None

def camera_init():
    global sensor

    sensor = Sensor(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
    sensor.reset()
    # sensor.set_hmirror(False)
    # sensor.set_vflip(False)

    sensor.set_framesize(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
    sensor.set_pixformat(Sensor.GRAYSCALE)

    # 初始化 JD9852 LCD + IDE
    Display.init(Display.JD9852, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)

    # 打开 LCD 背光
    lcd_bl = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_bl.value(1)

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

            img = sensor.snapshot()
            if BINARY_VISIBLE:
                img = img.binary([THRESHOLD])

            # 执行线性回归
            line = img.get_regression([(255,255) if BINARY_VISIBLE else THRESHOLD])
            if line:
                img.draw_line(line.line(), color=127)
                mag = line.magnitude()
            else:
                mag = "N/A"

            print("FPS %.2f, mag = %s" % (fps.fps(), mag))

            Display.show_image(img)

            del img
            gc.collect()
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
