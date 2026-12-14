# 同心圆检测 - 蓝紫圆环检测 (K230 WonderMK) —— 硬件加速版
# 方法: find_blobs 找红色区域 + find_circles 硬件加速找圆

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

# 赛题蓝紫色 LAB 阈值
BLUE_PURPLE = (30, 90, -50, 50, -70, -10)

def find_circles(img):
    """两步法: 先二值化蓝紫色, 再找圆"""
    # 先用二值化创建蓝紫色区域的二值图
    img_bin = img.binary([BLUE_PURPLE])
    
    # 在二值图上找圆
    # 参数: (threshold_frame_size, threshold_magnitude, x_gradient_mag, y_gradient_mag, r_min, r_max, r_step, x_stride, y_stride)
    circles = img_bin.find_circles(threshold=3500, x_margin=10, y_margin=10,
                                    r_margin=20, r_min=20, r_max=250, r_step=10)
    
    results = []
    if circles:
        for c in circles:
            results.append((c.x(), c.y(), c.r(), c.magnitude()))
        results.sort(key=lambda x: x[2])  # 按半径排序
    
    return results, circles

def main():
    print("=== 同心圆检测（硬件加速版）===")
    camera_init()
    fps = time.clock()

    try:
        while True:
            fps.tick()
            img = sensor.snapshot()

            circles, raw = find_circles(img)

            if circles:
                print(f"Circles: {len(circles)}")
                for cx, cy, r, mag in circles:
                    print(f"  center=({cx},{cy}) r={r} mag={mag}")
                    img.draw_circle(cx, cy, r, color=(0, 255, 0), thickness=2)
                
                # 标记圆心
                img.draw_cross(circles[0][0], circles[0][1], color=(255, 255, 0), size=12, thickness=2)
                img.draw_string_advanced(10, 10, 30, f"Circles: {len(circles)}", color=(0, 255, 0))
            else:
                img.draw_string_advanced(10, 10, 30, "No circles", color=(255, 0, 0))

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
