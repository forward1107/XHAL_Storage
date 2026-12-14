# 激光光斑检测 (K230 WonderMK) —— 硬件加速版
# 方法: Image.find_blobs() 硬件加速找高亮/紫色斑点
# 405nm 紫色激光在感光纸上呈亮紫/蓝白色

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

# ====== 激光光斑 LAB 阈值 ======
# 方案A: 高亮度（L很高）
# 方案B: 蓝紫色调（405nm紫色激光）
# 先用高亮度，因为激光光斑非常亮
LASER_BRIGHT = (80, 100, -50, 50, -70, 30)     # 高亮度: L>80
LASER_PURPLE = (30, 90, -50, 50, -70, -10)     # 蓝紫色调

def find_laser_spot(img):
    """用 find_blobs 找激光光斑"""
    # 先用高亮度阈值
    blobs = img.find_blobs([LASER_BRIGHT], pixels_threshold=5, area_threshold=5, merge=True)
    
    if not blobs:
        # 备选: 紫色阈值
        blobs = img.find_blobs([LASER_PURPLE], pixels_threshold=5, area_threshold=5, merge=True)
    
    if not blobs:
        return None, None, 0, 0
    
    # 取最大的 blob（最亮的光斑）
    blobs.sort(key=lambda b: b.area(), reverse=True)
    spot = blobs[0]
    return spot.cx(), spot.cy(), spot.area(), spot.density()

def main():
    print("=== 激光光斑检测（硬件加速版）===")
    camera_init()
    fps = time.clock()

    try:
        while True:
            fps.tick()
            img = sensor.snapshot()

            cx, cy, area, density = find_laser_spot(img)

            img.draw_cross(FRAME_CX, FRAME_CY, color=(80, 80, 80), size=15, thickness=1)

            if cx is not None and area > 3:
                dx = cx - FRAME_CX; dy = cy - FRAME_CY
                print(f"Laser: ({cx},{cy}) offset=({dx:+d},{dy:+d}) area={area}")
                img.draw_circle(cx, cy, 10, color=(0, 255, 255), thickness=3)
                img.draw_cross(cx, cy, color=(0, 255, 255), size=12, thickness=2)
                img.draw_string_advanced(10, 10, 30, f"Laser: ({cx},{cy})", color=(0, 255, 255))
                img.draw_string_advanced(10, 40, 30, f"Offset: ({dx:+d},{dy:+d})", color=(255, 255, 0))
                img.draw_line(FRAME_CX, FRAME_CY, cx, cy, color=(255, 0, 0), thickness=2)
            else:
                img.draw_string_advanced(10, 10, 30, "No laser spot", color=(255, 0, 0))

            img.draw_string_advanced(10, 70, 30, f"FPS: {int(fps.fps())}", color=(255, 255, 0))
            Display.show_image(img)

    except KeyboardInterrupt:
        print("user stop")
    except Exception as e:
        print(f"Exception: {e}")
    finally:
        camera_deinit()

if __name__ == "__main__":
    main()
