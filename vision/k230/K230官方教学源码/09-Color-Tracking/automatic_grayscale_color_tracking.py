# Automatic Grayscale Color Tracking for JD9852 LCD + IDE
#
# Track a grayscale object automatically using histogram percentile learning.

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

    sensor = Sensor(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
    sensor.reset()
    # sensor.set_hmirror(False)
    # sensor.set_vflip(False)
    sensor.set_framesize(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
    sensor.set_pixformat(Sensor.GRAYSCALE)

    # 初始化 JD9852 LCD + IDE
    Display.init(Display.JD9852, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)

    # 打开 LCD 背光
    lcd_backlight = Pin(25,Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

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
    frame_count = 0
    threshold = [128, 128]  # 初始灰度阈值
    # 定义中心 50x50 区域用于学习灰度
    r = [(DISPLAY_WIDTH//2)-25, (DISPLAY_HEIGHT//2)-25, 50, 50]

    while True:
        fps.tick()
        try:
            os.exitpoint()
            img = sensor.snapshot()

            if frame_count < 60:
                # 等待自动学习
                if frame_count == 0:
                    print("Auto algorithms running. Don't put any object in front of camera!")
                    print("Then hold object in the box for tracking...")
                img.draw_rectangle([v for v in r])
                frame_count += 1
            elif frame_count < 120:
                # 学习阈值
                if frame_count == 60:
                    print("Learning thresholds...")
                elif frame_count == 119:
                    print("Thresholds learned. Start tracking.")
                hist = img.get_histogram(roi=r)
                lo = hist.get_percentile(0.01)
                hi = hist.get_percentile(0.99)
                threshold[0] = (threshold[0] + lo.value()) // 2
                threshold[1] = (threshold[1] + hi.value()) // 2
                for blob in img.find_blobs([threshold], pixels_threshold=50, area_threshold=50, merge=True, margin=5):
                    img.draw_rectangle([v for v in blob.rect()])
                    img.draw_cross(blob.cx(), blob.cy())
                    img.draw_rectangle([v for v in r])
                frame_count += 1
                del hist
            else:
                # 正式跟踪
                for blob in img.find_blobs([threshold], pixels_threshold=50, area_threshold=50, merge=True, margin=5):
                    img.draw_rectangle([v for v in blob.rect()])
                    img.draw_cross(blob.cx(), blob.cy())

            Display.show_image(img)
            del img

            if frame_count >= 120:
                print("FPS:", fps.fps())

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
        print("Camera init")
        camera_init()
        camera_is_init = True
        print("Start capturing")
        capture_picture()
    finally:
        if camera_is_init:
            print("Camera deinit")
            gc.collect()
            camera_deinit()

if __name__ == "__main__":
    main()
