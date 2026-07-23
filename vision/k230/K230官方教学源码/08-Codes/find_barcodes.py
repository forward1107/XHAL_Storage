# Barcode Detection Example for K230 LCD (Single Channel, RGB)
#
# This example detects barcodes and displays results on LCD & CanMV-IDE
import time, math, os, gc, sys
from machine import Pin
from media.sensor import *
from media.display import *
from media.media import *

DISPLAY_WIDTH = 320
DISPLAY_HEIGHT = 240

# ---------------- Barcode Name Mapping ----------------
def barcode_name(code):
    if code.type() == image.EAN2: return "EAN2"
    if code.type() == image.EAN5: return "EAN5"
    if code.type() == image.EAN8: return "EAN8"
    if code.type() == image.UPCE: return "UPCE"
    if code.type() == image.ISBN10: return "ISBN10"
    if code.type() == image.UPCA: return "UPCA"
    if code.type() == image.EAN13: return "EAN13"
    if code.type() == image.ISBN13: return "ISBN13"
    if code.type() == image.I25: return "I25"
    if code.type() == image.DATABAR: return "DATABAR"
    if code.type() == image.DATABAR_EXP: return "DATABAR_EXP"
    if code.type() == image.CODABAR: return "CODABAR"
    if code.type() == image.CODE39: return "CODE39"
    if code.type() == image.PDF417: return "PDF417"
    if code.type() == image.CODE93: return "CODE93"
    if code.type() == image.CODE128: return "CODE128"
    return "UNKNOWN"

print("Barcode detection test")

sensor = None

try:
        # ---------- 初始化 Sensor ----------
        sensor = Sensor(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
        sensor.reset()

        # 单通道彩色显示
        sensor.set_framesize(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, crop = True)
        sensor.set_pixformat(Sensor.GRAYSCALE)



        # ---------- LCD 初始化 ----------
        lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
        lcd_backlight.value(1)

        Display.init(type=Display.JD9852, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)
        # 启动 Sensor
        sensor.run()
        # FPS 计时
        fps = time.clock()

        while True:
            fps.tick()
            if os.exitpoint():
                break

            # 获取一帧彩色图像
            img = sensor.snapshot()

            # 条码检测
            for code in img.find_barcodes():
                x, y, w, h = code.rect()
                img.draw_rectangle([x, y, w, h], color=(255, 0, 0))  # 红色矩形
                print("Barcode %s, Payload \"%s\", Rotation %.2f deg, Quality %d, FPS %.2f" % (
                    barcode_name(code),
                    code.payload(),
                    (180 * code.rotation()) / math.pi,
                    code.quality(),
                    fps.fps()
                ))

            # 显示图像
            Display.show_image(img)
            gc.collect()
            print("FPS:", fps.fps())

except KeyboardInterrupt:
        print("User stop")
except Exception as e:
        print(f"Exception '{e}'")
finally:
        if isinstance(sensor, Sensor):
            sensor.stop()
        Display.deinit()

        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)


