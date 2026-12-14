# 钢球检测 - 带中心点坐标返回
# 单球场景: 管道内只有一个小球在运动
# get_ball_center() 返回该球的图像坐标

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
# =========================

# ========== 全局对象 ==========
_pl = None
_yolo = None
_fps = None
_display_size = [320, 240]
_cx_target = 160  # 图像中心 x


def init_camera():
    """初始化 PipeLine + YOLO 模型"""
    global _pl, _yolo, _fps, _display_size, _cx_target

    try:
        lcd = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
        lcd.value(1)
    except:
        pass

    _pl = PipeLine(rgb888p_size=rgb888p_size, display_mode=display_mode)
    _pl.create()
    _display_size = _pl.get_display_size()
    _cx_target = _display_size[0] // 2

    _yolo = YOLO11(
        task_type="detect", mode="video",
        kmodel_path=kmodel_path, labels=labels,
        rgb888p_size=rgb888p_size,
        model_input_size=model_input_size,
        display_size=_display_size,
        conf_thresh=confidence_threshold,
        nms_thresh=nms_threshold,
        max_boxes_num=max_boxes_num,
        debug_mode=0
    )
    _yolo.config_preprocess()

    _fps = time.clock()
    print("[init] camera + yolo ready, display=%s" % str(_display_size))


def get_ball_center():
    """
    执行一帧检测，返回管道内钢球的中心点坐标 (图像坐标系)
    单球场景: 只取置信度最高的那一个

    Returns:
        [cx, cy, score] 或 None
            cx (int): 中心点 x 坐标 (像素)
            cy (int): 中心点 y 坐标 (像素)
            score (float): 置信度
        没检测到则返回 None
    """
    global _fps

    _fps.tick()
    os.exitpoint()

    img = _pl.get_frame()
    res = _yolo.run(img)

    # 清 OSD
    try:
        _pl.osd_img.clear()
    except:
        pass

    # 中心参考线
    try:
        _pl.osd_img.draw_line(_cx_target, 0, _cx_target, _display_size[1],
                              color=(50, 50, 50, 0))
    except:
        pass

    # 解析检测结果, 取置信度最高的一个
    best = None
    best_box = None  # 保存 x,y,w,h 用于画框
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

    # 画检测框 + 中心点 + 坐标
    if best and best_box:
        cx, cy, s = best
        x, y, w, h = best_box
        try:
            # 画检测框 (品红)
            _pl.osd_img.draw_rectangle(x, y, w, h, color=(255, 0, 255, 0), thickness=2)
            # 画中心十字 (黄)
            _pl.osd_img.draw_cross(cx, cy, color=(0, 255, 255, 0), size=8, thickness=2)
            # 显示坐标
            _pl.osd_img.draw_string_advanced(cx + 10, cy - 25, 16,
                "(%d,%d)" % (cx, cy),
                color=(0, 255, 255, 0))
        except:
            pass
        # 串口打印
        print("[ball] (%d, %d) conf=%.2f" % (cx, cy, s))

    # FPS
    try:
        _pl.osd_img.draw_string_advanced(5, 5, 22, "fps:%d" % int(_fps.fps()),
                                          color=(255, 255, 255, 0))
    except:
        pass

    _pl.show_image()
    gc.collect()
    return best


def deinit_all():
    """释放资源"""
    global _yolo, _pl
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


# ========== 主循环 (演示用) ==========
if __name__ == "__main__":
    try:
        init_camera()

        while True:
            ball = get_ball_center()
            # ball = [cx, cy, score] 或 None

    except KeyboardInterrupt:
        print("stopped")
    finally:
        deinit_all()
