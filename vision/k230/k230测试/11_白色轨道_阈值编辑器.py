# K230 白色轨道阈值编辑器 (OpenMV 风格)
# 上半部分: 二值化黑白预览 (调整阈值的视觉反馈)
# 下半部分: 原图 + blob 检测 (长宽比 > 8 的白色轨道)
# 严格对标官方 color_tracking 示例的 Sensor + Display 初始化

import time, os, gc, math
from machine import Pin
from media.sensor import *
from media.display import *
from media.media import *

# ========== 画面 ==========
FRAME_W  = 320
FRAME_H  = 240
# ==========================

# ========== 白色轨道阈值 (现场调) ==========
WHITE_TRACK = (61, 97, 12, -18, -31, 127)
# ===========================================

ASPECT_RATIO_MIN = 8.0
PIXELS_MIN       = 30

sensor = None

try:
    # ---- 相机 (对标官方示例: RGB565) ----
    sensor = Sensor(width=FRAME_W, height=FRAME_H)
    sensor.reset()
    sensor.set_framesize(width=FRAME_W, height=FRAME_H)
    sensor.set_pixformat(Sensor.RGB565)

    # ---- 显示 (对标官方示例: JD9852) ----
    Display.init(Display.JD9852, width=FRAME_W, height=FRAME_H, to_ide=True)
    lcd = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd.value(1)

    sensor.run()
    fps = time.clock()

    print("=== White Track Threshold Editor ===")
    print("  th: %s  ar > %.1f" % (str(WHITE_TRACK), ASPECT_RATIO_MIN))
    print("  upper half: binary mask")
    print("  lower half: original + track detection")

    while True:
        fps.tick()
        os.exitpoint()

        img = sensor.snapshot()

        # ===== 上半屏: 二值化黑白预览 =====
        binary = img.copy()
        binary.binary([WHITE_TRACK])
        # 缩放到半屏高度贴到画面上半部分
        img.draw_image(binary, 0, 0, FRAME_W, FRAME_H // 2)

        # 分隔线
        img.draw_line(0, FRAME_H // 2, FRAME_W - 1, FRAME_H // 2,
                      color=(0, 255, 0), thickness=1)

        # ===== find_blobs 找白色轨道 =====
        blobs = img.find_blobs([WHITE_TRACK],
                               pixels_threshold=PIXELS_MIN,
                               area_threshold=PIXELS_MIN,
                               merge=False)

        best = None
        best_area = 0
        if blobs:
            for b in blobs:
                w = b.w()
                h = b.h()
                if w < 2 or h < 2:
                    continue
                ratio = max(w, h) / min(w, h)
                if ratio >= ASPECT_RATIO_MIN:
                    a = b.area()
                    if a > best_area:
                        best = b
                        best_area = a

        # ===== 画检测结果 =====
        if best:
            x, y, w, h = best.x(), best.y(), best.w(), best.h()
            cx, cy = best.cx(), best.cy()
            ratio = max(w, h) / min(w, h) if min(w, h) > 0 else 0

            # 绿框
            img.draw_rectangle(x, y, w, h, color=(0, 255, 0), thickness=1)

            # 红线 (沿长边)
            if w >= h:
                img.draw_line(0, cy, FRAME_W - 1, cy,
                              color=(255, 0, 0), thickness=1)
            else:
                img.draw_line(cx, 0, cx, FRAME_H - 1,
                              color=(255, 0, 0), thickness=1)

            img.draw_circle(cx, cy, 4, color=(255, 0, 0), thickness=1)
            img.draw_string_advanced(x, max(0, y - 14), 14,
                "r:%.1f (%d,%d)" % (ratio, cx, cy),
                color=(255, 0, 0))

            # 串口
            if int(fps.fps()) > 0 and int(fps.fps()) % 15 == 0:
                print("[track] cx=%d cy=%d ratio=%.1f area=%d fps=%d" %
                      (cx, cy, ratio, best.area(), int(fps.fps())))

        # ===== 状态栏 =====
        status = "track:OK" if best else "track:--"
        img.draw_string_advanced(5, 3, 16,
            "%s  fps:%d" % (status, int(fps.fps())),
            color=(0, 255, 0))
        img.draw_string_advanced(5, FRAME_H - 14, 12,
            "th:%s" % str(WHITE_TRACK),
            color=(100, 100, 100))

        Display.show_image(img)
        gc.collect()

except KeyboardInterrupt:
    print("stopped")
except BaseException as e:
    print("Exception:", e)
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
    print("[deinit] done")
