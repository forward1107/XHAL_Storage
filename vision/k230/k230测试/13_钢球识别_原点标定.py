# 钢球检测 + 坐标原点标定 + 平面坐标系
# 摄像头垂直向下, 距白色管道 25cm
# 锁定原点后画水平/竖直红轴穿过原点, 显示球相对原点偏移

from libs.PipeLine import PipeLine
from libs.YOLO import YOLO11
from libs.Utils import *
import os, sys, gc, time
from machine import Pin

# ========== 参数 ==========
kmodel_path = "/sdcard/models/steel_ball_yolo11_320.kmodel"
labels = ["steel_ball"]
model_input_size = [320, 320]
display_mode = "jd9852"
rgb888p_size = [320, 240]

confidence_threshold = 0.5
nms_threshold = 0.45
max_boxes_num = 50

# ======== 原点标定参数 ========
CALIB_SECONDS   = 3
STABLE_THRESH   = 3
ORIGIN_RADIUS   = 8
# ======== 刻度参数  ========
PIXELS_PER_CM   = 10.5       # 每厘米对应像素数 (25cm距离初始估计)
TICK_SMALL_H    = 4          # 小刻度竖线半高 (px)
TICK_LARGE_H    = 8          # 大刻度(每5cm)竖线半高
# =============================

# ========== 全局 ==========
_pl = None
_yolo = None
_fps = None
_display_w = 320
_display_h = 240

# 原点
_origin = None
_origin_locked = False
_calib_start_ticks = 0
_calib_last_pos = None


def init_camera():
    global _pl, _yolo, _fps, _display_w, _display_h

    try:
        lcd = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
        lcd.value(1)
    except:
        pass

    _pl = PipeLine(rgb888p_size=rgb888p_size, display_mode=display_mode)
    _pl.create()
    ds = _pl.get_display_size()
    _display_w = ds[0]
    _display_h = ds[1]

    _yolo = YOLO11(
        task_type="detect", mode="video",
        kmodel_path=kmodel_path, labels=labels,
        rgb888p_size=rgb888p_size,
        model_input_size=model_input_size,
        display_size=[_display_w, _display_h],
        conf_thresh=confidence_threshold,
        nms_thresh=nms_threshold,
        max_boxes_num=max_boxes_num,
        debug_mode=0
    )
    _yolo.config_preprocess()

    _fps = time.clock()
    print("[init] camera + yolo ready, display=%dx%d" % (_display_w, _display_h))
    print("[origin] calibrate mode: %ds stable, thresh=%dpx" %
          (CALIB_SECONDS, STABLE_THRESH))


def detect_ball():
    """执行一帧 YOLO 检测, 返回 [cx, cy, score, x, y, w, h] 或 None"""
    global _fps

    _fps.tick()
    os.exitpoint()

    img = _pl.get_frame()
    res = _yolo.run(img)

    best = None
    best_box = None
    if res and len(res[0]) > 0:
        boxes = res[0]
        scores = res[2]
        for i in range(len(boxes)):
            x = int(round(boxes[i][0]))
            y = int(round(boxes[i][1]))
            w = int(round(boxes[i][2]))
            h = int(round(boxes[i][3]))
            cx = x + w // 2
            cy = y + h // 2
            s = float(scores[i])
            if best is None or s > best[2]:
                best = [cx, cy, s]
                best_box = [x, y, w, h]

    if best and best_box:
        return [best[0], best[1], best[2], best_box[0], best_box[1],
                best_box[2], best_box[3]]
    return None


# ========== 主循环 ==========
if __name__ == "__main__":
    try:
        init_camera()

        while True:
            # 检测
            ball = detect_ball()

            # ====== 原点标定逻辑 ======
            if not _origin_locked:
                now = time.ticks_ms()

                if ball:
                    cx, cy = ball[0], ball[1]

                    if _calib_last_pos is None:
                        # 第一次检测到球, 开始计时
                        _calib_start_ticks = now
                        _calib_last_pos = (cx, cy)
                        print("[origin] ball detected (%d,%d), start %ds timer" %
                              (cx, cy, CALIB_SECONDS))

                    else:
                        # 检查是否稳定
                        dx = abs(cx - _calib_last_pos[0])
                        dy = abs(cy - _calib_last_pos[1])
                        if dx <= STABLE_THRESH and dy <= STABLE_THRESH:
                            # 稳定, 检查时间
                            elapsed = time.ticks_diff(now, _calib_start_ticks) / 1000.0
                            if elapsed >= CALIB_SECONDS:
                                _origin = (cx, cy)
                                _origin_locked = True
                                print("[origin] LOCKED at (%d,%d) after %.1fs" %
                                      (cx, cy, elapsed))
                            # else: 继续等待
                        else:
                            # 球动了, 重新计时
                            _calib_start_ticks = now
                            _calib_last_pos = (cx, cy)
                            # 不打太多 print, 只在显著移动时
                            if dx > 5 or dy > 5:
                                print("[origin] ball moved, restart timer at (%d,%d)" %
                                      (cx, cy))
                else:
                    # 球丢了, 重置
                    if _calib_last_pos is not None:
                        print("[origin] ball lost, reset timer")
                    _calib_last_pos = None

            # ====== 画 OSD ======
            try:
                _pl.osd_img.clear()
            except:
                pass

            # ---- 坐标系 + 刻度 (原点锁定后才画) ----
            if _origin_locked and _origin:
                ox, oy = _origin
                try:
                    # X 轴: 水平红线
                    _pl.osd_img.draw_line(0, oy, _display_w - 1, oy,
                                          color=(255, 50, 50, 0), thickness=1)
                    # Y 轴: 竖直红线
                    _pl.osd_img.draw_line(ox, 0, ox, _display_h - 1,
                                          color=(255, 50, 50, 0), thickness=1)

                    # 原点标记
                    _pl.osd_img.draw_circle(ox, oy, ORIGIN_RADIUS,
                                            color=(255, 0, 0, 0), thickness=3)
                    _pl.osd_img.draw_cross(ox, oy, color=(255, 0, 0, 0),
                                           size=6, thickness=2)

                    # ---- X 轴刻度 (只在水平轴上标) ----
                    ppc = PIXELS_PER_CM  # pixels per cm
                    # 向右刻度
                    cm = 0
                    while True:
                        x_tick = int(ox + cm * ppc)
                        if x_tick >= _display_w:
                            break
                        if cm == 0:
                            cm += 1
                            continue  # 原点已画
                        if cm % 5 == 0:
                            # 大刻度
                            _pl.osd_img.draw_line(x_tick, oy - TICK_LARGE_H,
                                                  x_tick, oy + TICK_LARGE_H,
                                                  color=(255, 100, 100, 0), thickness=1)
                            _pl.osd_img.draw_string_advanced(x_tick - 6, oy + 10, 14,
                                "%d" % cm, color=(255, 150, 150, 0))
                        else:
                            # 小刻度
                            _pl.osd_img.draw_line(x_tick, oy - TICK_SMALL_H,
                                                  x_tick, oy + TICK_SMALL_H,
                                                  color=(255, 80, 80, 0), thickness=1)
                        cm += 1
                    # 向左刻度
                    cm = 1
                    while True:
                        x_tick = int(ox - cm * ppc)
                        if x_tick < 0:
                            break
                        if cm % 5 == 0:
                            _pl.osd_img.draw_line(x_tick, oy - TICK_LARGE_H,
                                                  x_tick, oy + TICK_LARGE_H,
                                                  color=(255, 100, 100, 0), thickness=1)
                            _pl.osd_img.draw_string_advanced(x_tick - 10, oy + 10, 14,
                                "-%d" % cm, color=(255, 150, 150, 0))
                        else:
                            _pl.osd_img.draw_line(x_tick, oy - TICK_SMALL_H,
                                                  x_tick, oy + TICK_SMALL_H,
                                                  color=(255, 80, 80, 0), thickness=1)
                        cm += 1
                except:
                    pass

            # ---- 画球 ----
            if ball:
                cx, cy, s, x, y, w, h = ball
                try:
                    # 品红框
                    _pl.osd_img.draw_rectangle(x, y, w, h,
                                               color=(255, 0, 255, 0), thickness=2)
                    # 黄色十字
                    _pl.osd_img.draw_cross(cx, cy,
                                           color=(0, 255, 255, 0), size=8, thickness=2)
                    # 绝对坐标
                    _pl.osd_img.draw_string_advanced(cx + 10, cy - 35, 14,
                        "(%d,%d)" % (cx, cy),
                        color=(0, 255, 255, 0))
                    # 相对原点偏移 (cm, 原点锁定后显示)
                    if _origin_locked and _origin:
                        ox, oy = _origin
                        dx_cm = (cx - ox) / PIXELS_PER_CM
                        dy_cm = (cy - oy) / PIXELS_PER_CM
                        sign_x = "+" if dx_cm >= 0 else ""
                        sign_y = "+" if dy_cm >= 0 else ""
                        _pl.osd_img.draw_string_advanced(cx + 10, cy - 17, 14,
                            "%s%.1fcm, %s%.1fcm" % (sign_x, dx_cm, sign_y, dy_cm),
                            color=(255, 255, 0, 0))
                except:
                    pass

            # ---- 左上角状态 ----
            try:
                if _origin_locked:
                    ox, oy = _origin
                    _pl.osd_img.draw_string_advanced(5, 5, 20,
                        "O:(%d,%d) %.1fpx/cm" % (ox, oy, PIXELS_PER_CM),
                        color=(255, 0, 0, 0))
                elif _calib_last_pos is not None:
                    elapsed = time.ticks_diff(time.ticks_ms(),
                                              _calib_start_ticks) / 1000.0
                    remain = max(0, CALIB_SECONDS - elapsed)
                    _pl.osd_img.draw_string_advanced(5, 5, 20,
                        "calib:%.1fs" % remain,
                        color=(255, 255, 0, 0))
                else:
                    _pl.osd_img.draw_string_advanced(5, 5, 20,
                        "calib:wait...",
                        color=(150, 150, 150, 0))
            except:
                pass

            # ---- FPS ----
            try:
                _pl.osd_img.draw_string_advanced(5, _display_h - 20, 16,
                    "fps:%d" % int(_fps.fps()),
                    color=(255, 255, 255, 0))
            except:
                pass

            _pl.show_image()
            gc.collect()

    except KeyboardInterrupt:
        print("stopped")
    finally:
        try:
            if _yolo:
                _yolo.deinit()
        except:
            pass
        try:
            if _pl:
                _pl.destroy()
        except:
            pass
        gc.collect()
        print("[deinit] done")
