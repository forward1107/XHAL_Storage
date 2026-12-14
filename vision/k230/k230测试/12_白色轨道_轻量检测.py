# K230 白色轨道检测 — 对标 OpenMV 检测+锁定流程
# Phase 1: 检测模式 (打印进度, 画框, 稳定后锁定)
# Phase 2: 锁定后持续跟踪
# 无 copy/binary/draw_image, 仅 find_blobs + draw_rectangle + draw_line

import time, os, gc, sys, math
from machine import Pin
from media.sensor import *
from media.display import *
from media.media import *

# ========== 画面 (和 09 一致) ==========
FRAME_W  = 320
FRAME_H  = 240
CX = FRAME_W // 2
CY = FRAME_H // 2
# ======================================

# ========== 白色轨道阈值 ==========
WHITE_TRACK = (61, 97, 12, -18, -31, 127)
# ================================

ASPECT_MIN  = 8.0
PIXELS_MIN  = 30

sensor = None
_frame_id = 0

try:
    # ======== 初始化 ========
    print("[init] sensor start...")
    sensor = Sensor(width=FRAME_W, height=FRAME_H)
    sensor.reset()
    sensor.set_framesize(width=FRAME_W, height=FRAME_H)
    sensor.set_pixformat(Sensor.RGB565)

    print("[init] display start...")
    Display.init(Display.JD9852, width=FRAME_W, height=FRAME_H, to_ide=True)
    lcd = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd.value(1)

    print("[init] sensor run...")
    sensor.run()
    fps = time.clock()

    print("[init] OK, enter detection phase")
    print("=" * 50)
    print("  WHITE_TRACK = %s" % str(WHITE_TRACK))
    print("  ASPECT_MIN  = %.1f" % ASPECT_MIN)
    print("  PIXELS_MIN  = %d" % PIXELS_MIN)
    print("=" * 50)

    # ======== Phase 1: 检测 + 稳定锁定 (对标 OpenMV for i in range(100)) ========
    print("[phase1] detecting white track...")
    best_blob = None
    prev_blob = None
    stable_count = 0
    STABLE_JUMP = 3
    STABLE_NEED = 5

    for i in range(200):
        fps.tick()
        os.exitpoint()
        img = sensor.snapshot()

        # 中心十字参考
        img.draw_cross(CX, CY, color=(128, 128, 128), size=10, thickness=1)

        # find_blobs
        try:
            blobs = img.find_blobs([WHITE_TRACK],
                                   pixels_threshold=PIXELS_MIN,
                                   area_threshold=PIXELS_MIN,
                                   merge=False)
        except:
            blobs = []

        # 选长宽比最大的
        best = None
        best_ratio = 0
        if blobs:
            for b in blobs:
                w = b.w()
                h = b.h()
                if w < 2 or h < 2:
                    continue
                ratio = max(w, h) / min(w, h)
                if ratio >= ASPECT_MIN and ratio > best_ratio:
                    best = b
                    best_ratio = ratio

        if best:
            x, y, w, h = best.x(), best.y(), best.w(), best.h()
            cx, cy = best.cx(), best.cy()
            ratio = max(w, h) / min(w, h)

            # 画绿框
            img.draw_rectangle(x, y, w, h, color=(0, 255, 0), thickness=1)

            # 画红线 (沿长边)
            if w >= h:
                img.draw_line(0, cy, FRAME_W - 1, cy,
                              color=(255, 0, 0), thickness=1)
            else:
                img.draw_line(cx, 0, cx, FRAME_H - 1,
                              color=(255, 0, 0), thickness=1)

            img.draw_circle(cx, cy, 4, color=(255, 0, 0), thickness=1)

            # 稳定判断
            if prev_blob is not None:
                dcx = abs(cx - prev_blob[0])
                dcy = abs(cy - prev_blob[1])
                if dcx < STABLE_JUMP and dcy < STABLE_JUMP:
                    stable_count += 1
                else:
                    stable_count = 0
            prev_blob = (cx, cy)

            best_blob = best

            if i % 15 == 0:
                print("[phase1] frame=%d cx=%d cy=%d w=%d h=%d ratio=%.1f stable=%d/%d  fps=%d" %
                      (i, cx, cy, w, h, ratio, stable_count, STABLE_NEED, int(fps.fps())))

            if stable_count >= STABLE_NEED and i >= 10:
                print("[phase1] LOCKED at frame=%d cx=%d cy=%d ratio=%.1f" %
                      (i, cx, cy, ratio))
                break
        else:
            # 没检测到
            if i % 30 == 0:
                print("[phase1] frame=%d no track found  fps=%d" %
                      (i, int(fps.fps())))

        img.draw_string_advanced(5, 5, 16,
            "detect... %d/200 stable:%d" % (i, stable_count),
            color=(255, 255, 0))
        Display.show_image(img)
        gc.collect()
        time.sleep_ms(5)

    # ======== Phase 2: 锁定后持续跟踪 ========
    print("[phase2] tracking mode start")
    if best_blob is None:
        print("[phase2] WARN: no track locked in phase1")
    else:
        print("[phase2] locked track: cx=%d cy=%d w=%d h=%d" %
              (best_blob.cx(), best_blob.cy(), best_blob.w(), best_blob.h()))

    while True:
        fps.tick()
        os.exitpoint()
        img = sensor.snapshot()

        img.draw_cross(CX, CY, color=(128, 128, 128), size=10, thickness=1)

        # find_blobs
        try:
            blobs = img.find_blobs([WHITE_TRACK],
                                   pixels_threshold=PIXELS_MIN,
                                   area_threshold=PIXELS_MIN,
                                   merge=False)
        except:
            blobs = []

        best = None
        best_ratio = 0
        if blobs:
            for b in blobs:
                w = b.w()
                h = b.h()
                if w < 2 or h < 2:
                    continue
                ratio = max(w, h) / min(w, h)
                if ratio >= ASPECT_MIN and ratio > best_ratio:
                    best = b
                    best_ratio = ratio

        if best:
            x, y, w, h = best.x(), best.y(), best.w(), best.h()
            cx, cy = best.cx(), best.cy()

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

            if _frame_id % 20 == 0:
                ratio = max(w, h) / max(1, min(w, h))
                print("[track] cx=%d cy=%d ratio=%.1f fps=%d" %
                      (cx, cy, ratio, int(fps.fps())))
        else:
            if _frame_id % 60 == 0:
                print("[track] lost  fps=%d" % int(fps.fps()))

        img.draw_string_advanced(5, 5, 16,
            "tracking  fps:%d  f:%d" % (int(fps.fps()), _frame_id),
            color=(0, 255, 0))
        Display.show_image(img)
        gc.collect()
        _frame_id += 1

except KeyboardInterrupt:
    print("[exit] user stop")
except BaseException as e:
    print("[error]", e)
finally:
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
    print("[exit] done")
