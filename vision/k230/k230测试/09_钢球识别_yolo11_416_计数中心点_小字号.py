# Steel ball YOLO11 dynamic detection for CanMV K230
# 416x416 版本：数量统计 + 中心点坐标 + 小字号标识
# 注意：必须使用 416x416 转换出来的 kmodel，不能直接用 320x320 的 kmodel。

from libs.PipeLine import PipeLine
from libs.YOLO import YOLO11
from libs.Utils import *
import os, sys, gc
import ulab.numpy as np
import image
from machine import Pin


# ========== 可调参数 ==========
# 请把 416x416 转换出来的模型放到这个位置
kmodel_path = "/sdcard/steel_ball/steel_ball_yolo11_416.kmodel"
labels = ["steel_ball"]

# 416 模型必须使用 416x416
model_input_size = [416, 416]

# 你的官方示例/当前成功脚本用的是 jd9852
display_mode = "jd9852"

# 摄像头送给 AI 的图像大小。416 版本建议先用 640x480，更接近普通摄像头比例。
# 如果帧率太低或显示异常，可以改回 [640, 360]。
rgb888p_size = [640, 480]

confidence_threshold = 0.45
nms_threshold = 0.45
max_boxes_num = 50

# 标识文字大小。觉得还大可以改 12；觉得太小可以改 18。
label_font_size = 14
count_font_size = 22

# 是否显示 steel_ball 字样。False 时只显示序号和置信度，画面更干净。
show_class_name = False

# 是否打印坐标到 CanMV IDE 控制台/串口
print_centers = True
print_interval = 1
# =============================


def safe_int(v):
    return int(round(float(v)))


def parse_detections(dets, display_size, rgb_size, model_size):
    """
    返回 items，每个 item 格式：
    [x, y, w, h, score, cls_id, center_display, center_camera, center_model]
    """
    items = []
    if not dets:
        return items

    try:
        boxes = dets[0]
        cls_ids = dets[1]
        scores = dets[2]
    except Exception:
        return items

    if not boxes:
        return items

    dw = display_size[0]
    dh = display_size[1]
    rw = rgb_size[0]
    rh = rgb_size[1]
    mw = model_size[0]
    mh = model_size[1]

    scale = min(float(mw) / float(rw), float(mh) / float(rh))
    pad_x = (float(mw) - float(rw) * scale) / 2.0
    pad_y = (float(mh) - float(rh) * scale) / 2.0

    for i in range(len(boxes)):
        try:
            x = safe_int(boxes[i][0])
            y = safe_int(boxes[i][1])
            w = safe_int(boxes[i][2])
            h = safe_int(boxes[i][3])
            cls_id = int(cls_ids[i])
            score = float(scores[i])

            cx_d = safe_int(x + w / 2)
            cy_d = safe_int(y + h / 2)

            if dw > 0 and dh > 0:
                cx_c = safe_int(float(cx_d) * float(rw) / float(dw))
                cy_c = safe_int(float(cy_d) * float(rh) / float(dh))
            else:
                cx_c = cx_d
                cy_c = cy_d

            cx_m = safe_int(float(cx_c) * scale + pad_x)
            cy_m = safe_int(float(cy_c) * scale + pad_y)

            items.append([x, y, w, h, score, cls_id, [cx_d, cy_d], [cx_c, cy_c], [cx_m, cy_m]])
        except Exception:
            pass

    return items


def draw_small_result(osd_img, items):
    """自定义绘制，替代官方 yolo.draw_result，避免 steel_ball 字太大。"""
    try:
        osd_img.clear()
    except Exception:
        pass

    box_color = (255, 0, 255, 0)      # 绿色/黄色系，具体颜色取决于固件 ARGB/RGBA 顺序
    text_color = (255, 255, 255, 0)   # 亮色文字
    center_color = (255, 255, 0, 0)

    count = len(items)

    try:
        osd_img.draw_string_advanced(5, 5, count_font_size, "balls:%d" % count, color=text_color)
    except Exception:
        pass

    for i in range(count):
        item = items[i]
        x = item[0]
        y = item[1]
        w = item[2]
        h = item[3]
        score = item[4]
        cls_id = item[5]
        center_display = item[6]
        cx = center_display[0]
        cy = center_display[1]

        try:
            osd_img.draw_rectangle(x, y, w, h, color=box_color, thickness=2)
        except Exception:
            pass

        # 中心点
        try:
            osd_img.draw_circle(cx, cy, 4, color=center_color, thickness=2)
        except Exception:
            pass
        try:
            osd_img.draw_line(cx - 7, cy, cx + 7, cy, color=center_color, thickness=1)
            osd_img.draw_line(cx, cy - 7, cx, cy + 7, color=center_color, thickness=1)
        except Exception:
            pass

        # 小字号标签。默认不显示 steel_ball，只显示编号和置信度，避免遮挡画面。
        if show_class_name:
            text = "%s %.2f" % (labels[cls_id], score)
        else:
            text = "%d %.2f" % (i + 1, score)

        try:
            ty = y - label_font_size - 3
            if ty < 28:
                ty = y + 3
            osd_img.draw_string_advanced(x, ty, label_font_size, text, color=text_color)
        except Exception:
            pass


def print_items(frame_id, items):
    if not print_centers:
        return
    if frame_id % print_interval != 0:
        return

    camera_centers = []
    model_centers = []
    display_centers = []
    scores = []

    for item in items:
        display_centers.append(item[6])
        camera_centers.append(item[7])
        model_centers.append(item[8])
        scores.append(round(item[4], 3))

    print("balls=%d, camera_centers=%s, model_centers=%s, display_centers=%s, scores=%s" % (
        len(items), camera_centers, model_centers, display_centers, scores
    ))


if __name__ == "__main__":
    try:
        lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
        lcd_backlight.value(1)
    except Exception as e:
        print("lcd backlight skip:", e)

    pl = None
    yolo = None
    frame_id = 0

    try:
        pl = PipeLine(rgb888p_size=rgb888p_size, display_mode=display_mode)
        pl.create()
        display_size = pl.get_display_size()

        print("display_size:", display_size)
        print("rgb888p_size:", rgb888p_size)
        print("model_input_size:", model_input_size)
        print("kmodel_path:", kmodel_path)

        yolo = YOLO11(
            task_type="detect",
            mode="video",
            kmodel_path=kmodel_path,
            labels=labels,
            rgb888p_size=rgb888p_size,
            model_input_size=model_input_size,
            display_size=display_size,
            conf_thresh=confidence_threshold,
            nms_thresh=nms_threshold,
            max_boxes_num=max_boxes_num,
            debug_mode=0
        )
        yolo.config_preprocess()

        while True:
            with ScopedTiming("total", 1):
                frame_id += 1
                img = pl.get_frame()
                res = yolo.run(img)

                items = parse_detections(res, display_size, rgb888p_size, model_input_size)
                draw_small_result(pl.osd_img, items)
                print_items(frame_id, items)

                pl.show_image()
                gc.collect()

    except KeyboardInterrupt:
        print("stopped")
    finally:
        try:
            if yolo:
                yolo.deinit()
        except Exception:
            pass
        try:
            if pl:
                pl.destroy()
        except Exception:
            pass
        gc.collect()
