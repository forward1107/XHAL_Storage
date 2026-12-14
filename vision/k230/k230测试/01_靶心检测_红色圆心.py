# 靶心检测 - 蓝紫/紫色圆心定位 (K230 WonderMK) —— 硬件加速版
# 方法: Image.find_blobs() 硬件加速颜色检测，零 Python 像素循环

import time, os, sys, math
from media.sensor import *
from media.display import *
from media.media import *

FRAME_W = 640
FRAME_H = 480
FRAME_CX = FRAME_W // 2
FRAME_CY = FRAME_H // 2

sensor = None

def camera_init():
    global sensor
    sensor = Sensor()
    sensor.reset()
    sensor.set_framesize(width=FRAME_W, height=FRAME_H)
    sensor.set_pixformat(Sensor.RGB888)
    Display.init(Display.VIRT, width=FRAME_W, height=FRAME_H, fps=30, to_ide=True)
    MediaManager.init()
    sensor.run()

def camera_deinit():
    global sensor
    sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()

# ====== 赛题目标颜色 LAB 阈值（你调这里）======
# LAB: L(亮度)0~100, A(红绿)-128~127, B(黄蓝)-128~127
# 蓝紫色: A偏负(蓝)~偏正(紫), B偏负(蓝)
BLUE_PURPLE = (72, 100, 3, 26, -43, -28) # 蓝紫色通用阈值

def find_target_center(img):
    """用硬件加速 find_blobs 找蓝紫色区域靶心"""
    blobs = img.find_blobs([BLUE_PURPLE], pixels_threshold=20, area_threshold=20, merge=True)
    if not blobs:
        return None, None, 0

    # 找最小的 blob（靶心是最小的红色点）
    blobs.sort(key=lambda b: b.area())
    target = blobs[0]
    return target.cx(), target.cy(), target.area()

def main():
    print("=== 靶心检测（硬件加速版）===")
    camera_init()
    fps = time.clock()

    try:
        while True:
            fps.tick()
            img = sensor.snapshot()

            cx, cy, area = find_target_center(img)

            if area > 10:
                print(f"(cx={cx},cy={cy}) area={area}")
                img.draw_cross(cx, cy, color=(0, 255, 0), size=15, thickness=2)
                img.draw_circle(cx, cy, 6, color=(0, 255, 0), thickness=2)
                img.draw_string_advanced(10, 10, 30, f"Target: ({cx},{cy})", color=(0, 255, 0))
            else:
                img.draw_string_advanced(10, 10, 30, "No target", color=(255, 0, 0))

            img.draw_string_advanced(10, 50, 30, f"FPS: {int(fps.fps())}", color=(255, 255, 0))
            img.draw_cross(FRAME_CX, FRAME_CY, color=(128, 128, 128), size=10, thickness=1)
            Display.show_image(img)

    except KeyboardInterrupt:
        print("user stop")
    except Exception as e:
        print(f"Exception: {e}")
    finally:
        camera_deinit()

if __name__ == "__main__":
    main()
