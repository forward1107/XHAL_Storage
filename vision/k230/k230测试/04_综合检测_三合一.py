# 综合检测 - 靶心+同心圆+激光 (K230 WonderMK) —— 硬件加速版
# 全部使用 Image 硬件加速方法

import time, os, sys, math
from media.sensor import *
from media.display import *
from media.media import *

FRAME_W = 640; FRAME_H = 480
FRAME_CX = FRAME_W // 2; FRAME_CY = FRAME_H // 2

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

# === 颜色阈值（LAB）调这里 ===
# 蓝紫色: A偏负(蓝)~偏正(紫), B偏负(蓝)
BLUE_PURPLE = (30, 90, -50, 50, -70, -10)   # 通用蓝紫
LASER_BRIGHT = (80, 100, -50, 50, -70, 30)  # 高亮度激光

def detect_red_target(img):
    blobs = img.find_blobs([BLUE_PURPLE], pixels_threshold=20, area_threshold=20, merge=True)
    if not blobs: return None, None, 0
    blobs.sort(key=lambda b: b.area())
    t = blobs[0]
    return t.cx(), t.cy(), t.area()

def detect_circles_on_red(img):
    # 复制一份做二值化（不破坏原图）
    cp = img.copy()
    cp.binary([BLUE_PURPLE])
    circles = cp.find_circles(threshold=3500, x_margin=10, y_margin=10,
                               r_margin=20, r_min=15, r_max=250, r_step=10)
    return [(c.x(), c.y(), c.r(), c.magnitude()) for c in circles] if circles else []

def detect_laser_spot(img):
    blobs = img.find_blobs([LASER_BRIGHT, BLUE_PURPLE],
                            pixels_threshold=5, area_threshold=5, merge=True)
    if not blobs: return None, None, 0
    blobs.sort(key=lambda b: b.area(), reverse=True)
    s = blobs[0]
    return s.cx(), s.cy(), s.area()

def main():
    print("=== 综合检测（硬件加速版）===")
    camera_init()
    fps = time.clock()

    try:
        while True:
            fps.tick()
            img = sensor.snapshot()

            # 1. 靶心
            tx, ty, ta = detect_red_target(img)
            if ta > 10:
                img.draw_cross(tx, ty, color=(0, 255, 0), size=12, thickness=2)
                img.draw_string_advanced(10, 10, 25, f"Target: ({tx},{ty})", color=(0, 255, 0))

            # 2. 同心圆
            clist = detect_circles_on_red(img)
            if clist:
                for cx, cy, r, _ in clist:
                    img.draw_circle(cx, cy, r, color=(255, 255, 0), thickness=2)
                img.draw_string_advanced(10, 35, 25, f"Circles: {len(clist)}", color=(255, 255, 0))

            # 3. 激光
            lx, ly, la = detect_laser_spot(img)
            if la > 3:
                img.draw_circle(lx, ly, 8, color=(0, 255, 255), thickness=3)
                img.draw_cross(lx, ly, color=(0, 255, 255), size=10, thickness=2)
                img.draw_line(FRAME_CX, FRAME_CY, lx, ly, color=(255, 0, 0), thickness=1)
                dx = lx - FRAME_CX; dy = ly - FRAME_CY
                img.draw_string_advanced(10, 60, 25, f"Laser offset: ({dx:+d},{dy:+d})", color=(0, 255, 255))

            img.draw_cross(FRAME_CX, FRAME_CY, color=(80, 80, 80), size=10, thickness=1)
            img.draw_string_advanced(10, 85, 25, f"FPS: {int(fps.fps())}", color=(255, 255, 255))
            Display.show_image(img)

    except KeyboardInterrupt:
        print("user stop")
    except Exception as e:
        print(f"Exception: {e}")
    finally:
        camera_deinit()

if __name__ == "__main__":
    main()
