# 钢球检测 - 简化版: 只检测钢球 + 显示中心 + FPS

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

if __name__ == "__main__":
    try:
        lcd = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
        lcd.value(1)
    except:
        pass

    pl = None
    yolo = None
    fps = time.clock()

    try:
        pl = PipeLine(rgb888p_size=rgb888p_size, display_mode=display_mode)
        pl.create()
        display_size = pl.get_display_size()

        yolo = YOLO11(
            task_type="detect", mode="video",
            kmodel_path=kmodel_path, labels=labels,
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
            fps.tick()
            os.exitpoint()

            img = pl.get_frame()
            res = yolo.run(img)

            try:
                pl.osd_img.clear()
            except:
                pass

            # 画中心十字参考线
            cx_target = display_size[0] // 2
            try:
                pl.osd_img.draw_line(cx_target, 0, cx_target, display_size[1],
                                     color=(50, 50, 50, 0))
            except:
                pass

            # 显示 FPS
            try:
                pl.osd_img.draw_string_advanced(5, 5, 22, "fps:%d" % int(fps.fps()),
                                                color=(255, 255, 255, 0))
            except:
                pass

            # 检测钢球
            items = []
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
                    items.append([x, y, w, h, float(scores[i]), [cx, cy]])

            # 画检测框 + 中心点
            for item in items:
                x, y, w, h = item[0], item[1], item[2], item[3]
                cx, cy = item[5][0], item[5][1]
                try:
                    pl.osd_img.draw_rectangle(x, y, w, h, color=(255, 0, 255, 0), thickness=2)
                    pl.osd_img.draw_cross(cx, cy, color=(0, 255, 255, 0), size=8, thickness=2)
                except:
                    pass

                # 显示中心坐标 + 偏差
                err = cx - cx_target
                try:
                    pl.osd_img.draw_string_advanced(5, 30, 18,
                        "center:(%d,%d) err:%+d" % (cx, cy, err),
                        color=(0, 255, 255, 0))
                except:
                    pass

            pl.show_image()
            gc.collect()

    except KeyboardInterrupt:
        print("stopped")
    finally:
        try:
            if yolo: yolo.deinit()
        except:
            pass
        try:
            if pl: pl.destroy()
        except:
            pass
        gc.collect()
