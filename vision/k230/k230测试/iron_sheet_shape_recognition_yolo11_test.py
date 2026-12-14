# Iron sheet shape recognition: class 0/1/2/3
# CanMV K230 YOLO11 detect test
# 模型输入：320x320
# 功能：动态检测 + 小字号标签 + 数量统计 + 中心点坐标打印

from libs.PipeLine import PipeLine
from libs.YOLO import YOLO11
from libs.Utils import *
import os, sys, gc
import ulab.numpy as np
import image
from machine import Pin


# ========== 可调参数 ==========
KMODEL_PATH_CANDIDATES = ["/sdcard/models/Iron_sheet_shape_recognition.kmodel", "/sdcard/Iron_sheet_shape_recognition.kmodel", "/sdcard/steel_ball/Iron_sheet_shape_recognition.kmodel"]
labels = ["0", "1", "2", "3"]
model_input_size = [320, 320]

display_mode = "jd9852"
rgb888p_size = [640, 360]

confidence_threshold = 0.45
nms_threshold = 0.45
max_boxes_num = 50

label_font_size = 14
count_font_size = 22
print_results = True
print_interval = 1
# =============================


def find_existing_file(paths):
    for p in paths:
        try:
            os.stat(p)
            return p
        except Exception:
            pass
    return paths[0]


def safe_int(v):
    return int(round(float(v)))


def parse_detections(dets, display_size, rgb_size, model_size):
    # item: [x, y, w, h, score, cls_id, center_display, center_camera, center_model]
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


def get_color(cls_id):
    colors = [
        (255, 0, 255, 0),
        (255, 255, 0, 0),
        (255, 0, 128, 255),
        (255, 255, 128, 0),
        (255, 128, 255, 0),
        (255, 0, 255, 255),
    ]
    return colors[cls_id % len(colors)]


def draw_results(osd_img, items):
    try:
        osd_img.clear()
    except Exception:
        pass

    text_color = (255, 255, 255, 0)
    center_color = (255, 255, 0, 0)

    # 统计每类数量
    counts = [0 for _ in range(len(labels))]
    for item in items:
        cls_id = item[5]
        if 0 <= cls_id < len(counts):
            counts[cls_id] += 1

    # 左上角显示总数和分类数量
    try:
        osd_img.draw_string_advanced(5, 5, count_font_size, "total:%d" % len(items), color=text_color)
        y0 = 5 + count_font_size + 2
        line = ""
        for i in range(len(labels)):
            if counts[i] > 0:
                if len(line) > 0:
                    line += " "
                line += "%s:%d" % (labels[i], counts[i])
        if line != "":
            osd_img.draw_string_advanced(5, y0, label_font_size, line, color=text_color)
    except Exception:
        pass

    for i in range(len(items)):
        item = items[i]
        x = item[0]
        y = item[1]
        w = item[2]
        h = item[3]
        score = item[4]
        cls_id = item[5]
        cx = item[6][0]
        cy = item[6][1]
        color = get_color(cls_id)

        try:
            osd_img.draw_rectangle(x, y, w, h, color=color, thickness=2)
        except Exception:
            pass

        try:
            osd_img.draw_circle(cx, cy, 4, color=center_color, thickness=2)
        except Exception:
            pass

        try:
            name = labels[cls_id] if 0 <= cls_id < len(labels) else str(cls_id)
            text = "%s %.2f" % (name, score)
            ty = y - label_font_size - 3
            if ty < 45:
                ty = y + 3
            osd_img.draw_string_advanced(x, ty, label_font_size, text, color=text_color)
        except Exception:
            pass


def print_items(frame_id, items):
    if not print_results:
        return
    if frame_id % print_interval != 0:
        return

    names = []
    scores = []
    camera_centers = []
    model_centers = []
    display_centers = []

    for item in items:
        cls_id = item[5]
        name = labels[cls_id] if 0 <= cls_id < len(labels) else str(cls_id)
        names.append(name)
        scores.append(round(item[4], 3))
        display_centers.append(item[6])
        camera_centers.append(item[7])
        model_centers.append(item[8])

    print("total=%d, labels=%s, scores=%s, camera_centers=%s, model_centers=%s, display_centers=%s" % (
        len(items), names, scores, camera_centers, model_centers, display_centers
    ))


if __name__ == "__main__":
    kmodel_path = find_existing_file(KMODEL_PATH_CANDIDATES)
    print("kmodel_path:", kmodel_path)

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
        print("labels:", labels)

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
                draw_results(pl.osd_img, items)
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
