# 靶心瞄准检测 — cv_lite 硬件加速版 (V1.0.1)
# 策略: 识别黑色边框四边形 → 滤除杂波 → 计算对角线交点(靶心) → UART输出
# 参考: recdetect2.py (OpenCV)、矩形8.3.1.py (K230)
#
# V1.0.1: 射线法(point_in_quad)替换包围盒采样，修复白色背景误判
#
# 过滤逻辑:
#   1. 四边形顶点数=4 + 凸包
#   2. 面积 > MIN_AREA
#   3. 四边形内部白色占比足够高（射线法精确判断）
#   4. 长宽比 1.0~3.0
#   5. 丢失时保持上一帧数据 (hold)
#
# UART: [0xAA][0x06][xH][xL][yH][yL][aH][aL][0x55]

import time, os, sys, math
from media.sensor import *
from media.display import *
from media.media import *
from machine import UART, FPIOA
import cv_lite

# ====== 图像参数 ======
FRAME_W = 640
FRAME_H = 480
FRAME_CX = FRAME_W // 2
FRAME_CY = FRAME_H // 2

# ====== cv_lite 矩形检测参数 ======
CANNY1 = 50
CANNY2 = 150
APPROX_EPS = 0.04
AREA_MIN_RATIO = 0.001
MAX_ANGLE_COS = 0.5
GAUSS_BLUR = 5
image_shape = [FRAME_H, FRAME_W]

# ====== 滤波器参数 ======
MIN_AREA = 2000              # 最小面积 (像素²)
MAX_ASPECT = 3.0             # 最大长宽比

# ====== UART ======
FPIOA_OBJ = FPIOA()
FPIOA_OBJ.set_function(11, FPIOA_OBJ.UART2_TXD)
FPIOA_OBJ.set_function(12, FPIOA_OBJ.UART2_RXD)
uart = UART(UART.UART2, baudrate=115200,
            bits=UART.EIGHTBITS, parity=UART.PARITY_NONE,
            stop=UART.STOPBITS_ONE)

sensor = None

# ====== 帧保持缓存 ======
last_center = (FRAME_CX, FRAME_CY)
last_area = 0
last_corners = None

# ====== 摄像头 ======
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

# ====== 工具函数 ======
def sort_corners(pts):
    """将 4 个角点排序为: TL, TR, BR, BL"""
    s = [p[0] + p[1] for p in pts]
    d = [p[0] - p[1] for p in pts]
    rect = [None] * 4
    rect[0] = pts[s.index(min(s))]
    rect[2] = pts[s.index(max(s))]
    rect[1] = pts[d.index(min(d))]
    rect[3] = pts[d.index(max(d))]
    return rect

def line_intersection(p1, p2, p3, p4):
    """计算两条线段 (p1-p2) 和 (p3-p4) 的交点"""
    x1, y1 = p1; x2, y2 = p2
    x3, y3 = p3; x4, y4 = p4
    denom = (x1-x2)*(y3-y4) - (y1-y2)*(x3-x4)
    if denom == 0:
        return None
    t = ((x1-x3)*(y3-y4) - (y1-y3)*(x3-x4)) / denom
    return (int(x1 + t*(x2-x1)), int(y1 + t*(y2-y1)))

def point_in_quad(pt, corners):
    """射线法 (ray casting) 判断点是否在四边形内部"""
    x, y = pt
    inside = False
    n = len(corners)
    j = n - 1
    for i in range(n):
        xi, yi = corners[i]
        xj, yj = corners[j]
        if ((yi > y) != (yj > y)) and (x < (xj-xi)*(y-yi)/(yj-yi) + xi):
            inside = not inside
        j = i
    return inside

def check_inside_white(img_np, corners):
    """射线法精确白色检测: 内缩ROI内采样 + point_in_quad校验"""
    xs = [c[0] for c in corners]
    ys = [c[1] for c in corners]
    min_x, max_x = max(0, min(xs)), min(FRAME_W-1, max(xs))
    min_y, max_y = max(0, min(ys)), min(FRAME_H-1, max(ys))

    bx_w = max_x - min_x + 1
    bx_h = max_y - min_y + 1
    if bx_w <= 8 or bx_h <= 8:
        return False, 0.0

    # 内缩20%避开黑边框
    mx = int(bx_w * 0.20); my = int(bx_h * 0.20)
    rx = min_x + mx; ry = min_y + my
    rw = bx_w - 2*mx; rh = bx_h - 2*my
    if rw < 4 or rh < 4:
        return False, 0.0

    # 5×5=25采样点, 射线法判断内外, numpy读取颜色
    bright = 0; inside_total = 0
    for gy in range(5):
        sy = ry + (rh * gy) // 5
        if sy >= FRAME_H: continue
        row = img_np[sy]
        for gx in range(5):
            sx = rx + (rw * gx) // 5
            if sx >= FRAME_W: continue
            if not point_in_quad((sx, sy), corners):
                continue
            inside_total += 1
            if int(row[sx, 0]) > 100 and int(row[sx, 1]) > 100 and int(row[sx, 2]) > 100:
                bright += 1

    if inside_total == 0:
        return False, 0.0
    ratio = bright / inside_total * 100
    return ratio > 30, ratio

def pack_uart(center, area):
    """UART 封包: [0xAA][0x06][xH][xL][yH][yL][aH][aL][0x55]"""
    x, y = int(center[0]), int(center[1])
    a = int(area)
    data = bytearray()
    data.append(0xAA)
    data.append(0x06)
    data.append((x >> 8) & 0xFF); data.append(x & 0xFF)
    data.append((y >> 8) & 0xFF); data.append(y & 0xFF)
    data.append((a >> 8) & 0xFF); data.append(a & 0xFF)
    data.append(0x55)
    uart.write(data)

# ====== 主循环 ======
def main():
    global last_center, last_area, last_corners
    print("=== 靶心瞄准检测 ===")
    camera_init()
    fps = time.clock()

    try:
        while True:
            fps.tick()
            img = sensor.snapshot()
            img_np = img.to_numpy_ref()

            # ---- 1. cv_lite 硬件加速找矩形 ----
            rects = cv_lite.rgb888_find_rectangles_with_corners(
                image_shape, img_np,
                CANNY1, CANNY2,
                APPROX_EPS,
                AREA_MIN_RATIO,
                MAX_ANGLE_COS,
                GAUSS_BLUR
            )

            best_center = None
            best_area = 0
            best_corners = None

            if rects:
                for r in rects:
                    x, y, w, h = int(r[0]), int(r[1]), int(r[2]), int(r[3])
                    area = w * h

                    # 滤波器1: 面积
                    if area < MIN_AREA:
                        continue

                    # 滤波器2: 长宽比
                    aspect = max(w, h) / min(w, h) if min(w, h) > 0 else 999
                    if aspect < 1.0 or aspect > MAX_ASPECT:
                        continue

                    corners_pts = [(int(r[4]), int(r[5])),
                                   (int(r[6]), int(r[7])),
                                   (int(r[8]), int(r[9])),
                                   (int(r[10]), int(r[11]))]

                    # 滤波器3: 内部白色检测 (射线法)
                    valid, white_ratio = check_inside_white(img_np, corners_pts)
                    if not valid:
                        continue

                    # 排序角点 + 对角线求交点
                    sorted_c = sort_corners(corners_pts)
                    center = line_intersection(sorted_c[0], sorted_c[2], sorted_c[1], sorted_c[3])
                    if center is None:
                        continue

                    if area > best_area:
                        best_area = area
                        best_center = center
                        best_corners = sorted_c

            # ---- 3. 检测结果处理 ----
            if best_center is not None:
                last_center = best_center
                last_area = best_area
                last_corners = best_corners

                pack_uart(last_center, last_area)
                print(f"Target: ({last_center[0]},{last_center[1]}) area={last_area}")

                for i in range(4):
                    p1 = last_corners[i]; p2 = last_corners[(i+1)%4]
                    img.draw_line(p1[0], p1[1], p2[0], p2[1], color=(0, 255, 0), thickness=2)
                    img.draw_circle(p1[0], p1[1], 4, color=(255, 0, 0), fill=True)
                    img.draw_string_advanced(p1[0], p1[1], 20, f"P{i}", color=(255, 255, 255))

                img.draw_cross(last_center[0], last_center[1], color=(0, 0, 255), size=15, thickness=2)
                img.draw_circle(last_center[0], last_center[1], 6, color=(0, 0, 255), thickness=2)
                img.draw_string_advanced(10, 10, 30,
                    f"Center: ({last_center[0]},{last_center[1]})", color=(0, 255, 0))

                dx = last_center[0] - FRAME_CX
                dy = last_center[1] - FRAME_CY
                img.draw_string_advanced(10, 40, 30,
                    f"Offset: ({dx:+d},{dy:+d})", color=(255, 255, 0))
                img.draw_line(FRAME_CX, FRAME_CY, last_center[0], last_center[1],
                    color=(0, 255, 255), thickness=1)

            else:
                if last_corners is not None:
                    for i in range(4):
                        p1 = last_corners[i]; p2 = last_corners[(i+1)%4]
                        img.draw_line(p1[0], p1[1], p2[0], p2[1], color=(100, 100, 100), thickness=1)
                    img.draw_cross(last_center[0], last_center[1], color=(100, 100, 100), size=10, thickness=1)
                    img.draw_string_advanced(10, 10, 30, "Hold last", color=(100, 100, 100))
                else:
                    img.draw_string_advanced(10, 10, 30, "No target", color=(255, 0, 0))

            img.draw_cross(FRAME_CX, FRAME_CY, color=(128, 128, 128), size=10, thickness=1)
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
