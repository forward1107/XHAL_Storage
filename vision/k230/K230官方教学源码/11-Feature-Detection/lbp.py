# Local Binary Patterns (LBP) Example with JD9852 LCD + IDE
#
# Visualize LBP features on live camera feed with face detection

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

def camera_drop(frame_count):
    for _ in range(frame_count):
        os.exitpoint()
        sensor.snapshot()  # 丢掉若干帧，让传感器稳定

def capture_picture():
    # 创建绘图图像
    draw_img = image.Image(DISPLAY_WIDTH, DISPLAY_HEIGHT, image.ARGB8888)
    draw_img.draw_string_advanced(0, 0, 32, "Please wait...")
    draw_img.draw_string_advanced(0, 32, 32, "请稍后。。。")
    Display.show_image(draw_img)

    # 加载 HaarCascade
    face_cascade = image.HaarCascade("frontalface", stages=25)
    print(face_cascade)

    d0 = None
    camera_drop(90)  # 丢掉前 90 帧

    fps = time.clock()

    while True:
        fps.tick()
        try:
            os.exitpoint()
            draw_img.clear()

            img = sensor.snapshot()
            objects = img.find_features(face_cascade, threshold=0.5, scale_factor=1.25)

            if objects:
                face = objects[0]
                d1 = img.find_lbp(face)
                if d0 is None:
                    d0 = d1
                else:
                    dist = image.match_descriptor(d0, d1)
                    draw_img.draw_string_advanced(0, 32, 32, "Match %d%%" % dist)
                    print("Match %d%%" % dist)

                draw_img.draw_rectangle([v*SCALE for v in face])

            draw_img.draw_string_advanced(0, 0, 32, "FPS: %.2f" % fps.fps())
            Display.show_image(draw_img)

            del img
            gc.collect()

        except KeyboardInterrupt:
            print("user stop")
            break
        except BaseException as e:
            import sys
            sys.print_exception(e)
            break

    del draw_img
    gc.collect()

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
