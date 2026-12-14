# 白色轨道检测 - 长宽比筛选 + 中线标定
# 使用 find_blobs 找白色色块, 筛选长宽比 > 8 的 (细长轨道)
# 沿轨道方向画一条细红线作为标定中线
# 画面参数与 09_钢球识别 完全一致 (PipeLine + jd9852 + 320x240)

from libs.PipeLine import PipeLine
from libs.Utils import *
import os, sys, gc, time, math
from machine import Pin

# ========== 画面参数 (和 09 一致) ==========
display_mode = "jd9852"
rgb888p_size = [320, 240]
# =========================================

# ========== 白色轨道阈值 (用户标定结果) ==========
WHITE_TRACK = (61, 97, 12, -18, -31, 127)
# =============================================

# ========== 筛选参数 ==========
ASPECT_RATIO_MIN = 8.0   # 长宽比阈值: 大于此值认为是轨道
PIXELS_MIN = 30          # 最小像素数, 过滤噪点
# =====================

# ========== 全局对象 ==========
_pl = None
_fps = None
_display_size = [320, 240]


def init_camera():
    """初始化 PipeLine"""
    global _pl, _fps, _display_size

    try:
        lcd = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
        lcd.value(1)
    except:
        pass

    _pl = PipeLine(rgb888p_size=rgb888p_size, display_mode=display_mode)
    _pl.create()
    _display_size = _pl.get_display_size()

    _fps = time.clock()
    print("[init] pipeLine ready, display=%s" % str(_display_size))


def find_track_blobs(img):
    """
    用 find_blobs 找白色色块, 筛选长宽比 > 8 的细长轨道
    返回符合条件的 blob 列表
    """
    try:
        blobs = img.find_blobs(
            [WHITE_TRACK],
            pixels_threshold=PIXELS_MIN,
            area_threshold=PIXELS_MIN,
            merge=False
        )
    except:
        return []

    if not blobs:
        return []

    tracks = []
    for b in blobs:
        w = b.w()
        h = b.h()
        if w == 0 or h == 0:
            continue
        ratio = max(w, h) / min(w, h)
        if ratio >= ASPECT_RATIO_MIN:
            tracks.append(b)

    # 按面积排序, 最大的在前
    tracks.sort(key=lambda b: b.area(), reverse=True)
    return tracks


def blob_to_line(blob):
    """
    根据 blob 的矩形框, 计算轨道中线两个端点
    沿长边方向画线
    """
    x = blob.x()
    y = blob.y()
    w = blob.w()
    h = blob.h()

    if w >= h:
        # 水平方向轨道: 中线沿 x 轴
        mid_y = y + h // 2
        x1 = x
        y1 = mid_y
        x2 = x + w
        y2 = mid_y
    else:
        # 垂直方向轨道: 中线沿 y 轴
        mid_x = x + w // 2
        x1 = mid_x
        y1 = y
        x2 = mid_x
        y2 = y + h

    return x1, y1, x2, y2


def run():
    """主循环"""
    global _fps
    frame_count = 0

    while True:
        _fps.tick()
        os.exitpoint()

        img = _pl.get_frame()

        # 找白色轨道
        tracks = find_track_blobs(img)

        # 清 OSD
        try:
            _pl.osd_img.clear()
        except:
            pass

        # 画所有符合条件的轨道
        for i, b in enumerate(tracks):
            x, y, w, h = b.x(), b.y(), b.w(), b.h()
            cx, cy = b.cx(), b.cy()
            ratio = max(w, h) / max(1, min(w, h))

            # 画 blob 外框 (绿色, 细线)
            try:
                _pl.osd_img.draw_rectangle(x, y, w, h,
                                           color=(0, 255, 0, 0), thickness=1)
            except:
                pass

            # 画中线 (红色, 细线)
            x1, y1, x2, y2 = blob_to_line(b)
            try:
                _pl.osd_img.draw_line(x1, y1, x2, y2,
                                      color=(255, 0, 0, 0), thickness=1)
            except:
                pass

            # 标注信息
            try:
                _pl.osd_img.draw_string_advanced(x, y - 14, 14,
                    "r:%.1f (%d,%d)" % (ratio, cx, cy),
                    color=(255, 0, 0, 0))
            except:
                pass

        # 状态信息
        try:
            _pl.osd_img.draw_string_advanced(5, 5, 18,
                "tracks:%d  fps:%d" % (len(tracks), int(_fps.fps())),
                color=(255, 255, 255, 0))
        except:
            pass

        try:
            _pl.osd_img.draw_string_advanced(5, 28, 14,
                "th:%s  ar>%.1f" % (str(WHITE_TRACK), ASPECT_RATIO_MIN),
                color=(100, 100, 100, 0))
        except:
            pass

        # 串口打印
        if tracks and frame_count % 10 == 0:
            b = tracks[0]
            w, h = b.w(), b.h()
            ratio = max(w, h) / max(1, min(w, h))
            print("[track] %d found | best: cx=%d cy=%d w=%d h=%d ratio=%.1f" %
                  (len(tracks), b.cx(), b.cy(), w, h, ratio))

        _pl.show_image()
        gc.collect()
        frame_count += 1


def deinit_all():
    """释放资源"""
    global _pl
    try:
        if _pl:
            _pl.destroy()
    except:
        pass
    gc.collect()
    print("[deinit] done")


# ========== 入口 ==========
if __name__ == "__main__":
    try:
        init_camera()
        print("========================================")
        print("  White Track Detector")
        print("  Find blobs with aspect ratio > 8")
        print("  Draw red center line on track")
        print("========================================")
        run()

    except KeyboardInterrupt:
        print("stopped")
    finally:
        deinit_all()
