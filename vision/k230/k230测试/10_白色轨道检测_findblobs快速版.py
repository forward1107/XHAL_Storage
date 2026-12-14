# K230 白色轨道检测 — 快速版 (find_blobs 硬件加速)
# 对标 OpenMV 的 find_blobs 风格，无需预累计帧
# 使用 media.sensor 获取 Image 对象，支持原生 find_blobs
# 画面参数与 09_钢球识别 一致 (320x240, RGB888, jd9852)

import time, math, os, gc
from media.sensor import *
from media.display import *
from media.media import *
from machine import Pin

# ========== 画面参数 (和 09 PipeLine 一致) ==========
FRAME_W = 320
FRAME_H = 320
FRAME_CX = FRAME_W // 2
FRAME_CY = FRAME_H // 2
# ==================================================

# ========== 白色轨道阈值 (用户标定) ==========
WHITE_TRACK = (61, 97, 12, -18, -31, 127)
# ===========================================

# ========== 筛选参数 ==========
ASPECT_RATIO_MIN = 8.0  # 长宽比下限
PIXELS_MIN = 30         # 最小像素数
# =============================

sensor = None


def camera_init():
    global sensor
    try:
        lcd = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
        lcd.value(1)
    except:
        pass

    # Sensor 初始化 (对标官方颜色追踪示例)
    sensor = Sensor(width=FRAME_W, height=FRAME_H)
    sensor.reset()
    sensor.set_framesize(width=FRAME_W, height=FRAME_H)
    sensor.set_pixformat(Sensor.RGB888)

    # JD9852 = WonderMK 板载 LCD 面板 (非 HDMI)
    Display.init(Display.JD9852, width=FRAME_W, height=FRAME_H, to_ide=True)

    MediaManager.init()
    sensor.run()
    time.sleep_ms(300)
    print("[init] sensor + JD9852 ready %dx%d" % (FRAME_W, FRAME_H))


def find_track(img):
    """
    find_blobs 找白色色块，返回长宽比 > 8 的最大 blob
    对标 OpenMV find_largest_blob 风格
    """
    try:
        blobs = img.find_blobs(
            [WHITE_TRACK],
            pixels_threshold=PIXELS_MIN,
            area_threshold=PIXELS_MIN,
            merge=False
        )
    except:
        return None

    if not blobs:
        return None

    # 筛选长宽比 > 8，取面积最大的
    best = None
    best_area = 0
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

    return best


def draw_track(img, blob):
    """画绿色矩形框 + 红色中线"""
    x, y, w, h = blob.x(), blob.y(), blob.w(), blob.h()
    cx, cy = blob.cx(), blob.cy()

    # 绿色外框
    img.draw_rectangle(x, y, w, h, color=(0, 255, 0), thickness=1)

    # 红色中线 (沿长边方向画到图像边缘)
    if w >= h:
        # 水平方向: y = cy
        img.draw_line(0, cy, FRAME_W - 1, cy,
                      color=(255, 0, 0), thickness=1)
    else:
        # 垂直方向: x = cx
        img.draw_line(cx, 0, cx, FRAME_H - 1,
                      color=(255, 0, 0), thickness=1)

    # 中心点
    img.draw_circle(cx, cy, 4, color=(255, 0, 0), thickness=1)

    # 标注信息
    ratio = max(w, h) / min(w, h) if min(w, h) > 0 else 0
    img.draw_string_advanced(x, max(0, y - 14), 14,
        "r:%.1f (%d,%d)" % (ratio, cx, cy),
        color=(255, 0, 0))


def main():
    camera_init()
    fps = time.clock()

    print("========================================")
    print("  White Track Detector (fast find_blobs)")
    print("  th: %s  ar > %.1f" % (str(WHITE_TRACK), ASPECT_RATIO_MIN))
    print("========================================")

    frame_count = 0

    try:
        while True:
            fps.tick()
            img = sensor.snapshot()

            blob = find_track(img)

            if blob:
                draw_track(img, blob)

            # 状态栏
            status = "track:OK" if blob else "track:--"
            img.draw_string_advanced(5, 5, 18,
                "%s  fps:%d" % (status, int(fps.fps())),
                color=(255, 255, 255))
            img.draw_string_advanced(5, FRAME_H - 16, 14,
                "th:%s  ar>%.1f" % (str(WHITE_TRACK), ASPECT_RATIO_MIN),
                color=(100, 100, 100))

            # 串口 (每 15 帧打印一次)
            if blob and frame_count % 15 == 0:
                w, h = blob.w(), blob.h()
                ratio = max(w, h) / max(1, min(w, h))
                print("[track] cx=%d cy=%d w=%d h=%d ratio=%.1f area=%d" %
                      (blob.cx(), blob.cy(), w, h, ratio, blob.area()))

            Display.show_image(img)
            gc.collect()
            frame_count += 1

    except KeyboardInterrupt:
        print("stopped")
    except Exception as e:
        print("Exception:", e)
    finally:
        sensor.stop()
        Display.deinit()
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        MediaManager.deinit()
        print("[deinit] done")


if __name__ == "__main__":
    main()
