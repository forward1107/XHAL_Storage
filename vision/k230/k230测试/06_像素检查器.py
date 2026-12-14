# 像素检查器 - 看看摄像头实际看到的目标是什么颜色值
# 把光点对准画面中央，终端会输出该点的 RGB 和 LAB 值
# 然后你就知道应该用什么样的阈值了

import time, math
from media.sensor import *
from media.display import *
from media.media import *

FRAME_W = 640; FRAME_H = 480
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

def rgb_to_lab(r, g, b):
    """简易 RGB → LAB 转换（近似）"""
    # 先归一化
    r_lin = r / 255.0
    g_lin = g / 255.0
    b_lin = b / 255.0
    
    # sRGB → Linear
    def srgb_to_linear(c):
        return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4
    
    r_lin = srgb_to_linear(r_lin)
    g_lin = srgb_to_linear(g_lin)
    b_lin = srgb_to_linear(b_lin)
    
    # Linear RGB → XYZ (D65)
    x = r_lin * 0.4124564 + g_lin * 0.3575761 + b_lin * 0.1804375
    y = r_lin * 0.2126729 + g_lin * 0.7151522 + b_lin * 0.0721750
    z = r_lin * 0.0193339 + g_lin * 0.1191920 + b_lin * 0.9503041
    
    # D65 参考白点
    xn, yn, zn = 0.95047, 1.0, 1.08883
    x /= xn; y /= yn; z /= zn
    
    def lab_f(t):
        return t ** (1/3) if t > 0.008856 else (7.787 * t + 16/116)
    
    fx, fy, fz = lab_f(x), lab_f(y), lab_f(z)
    
    L = int(116 * fy - 16)
    A = int(500 * (fx - fy))
    B = int(200 * (fy - fz))
    
    return L, A, B

def main():
    print("=== 像素检查器 ===")
    print("把目标光点对准画面中央，观察 RGB 和 LAB 值")
    camera_init()
    fps = time.clock()
    scan_col = FRAME_W // 2
    scan_row = FRAME_H // 2
    radius = 40  # 扫描范围半径

    try:
        while True:
            fps.tick()
            img = sensor.snapshot()
            img_np = img.to_numpy_ref()

            # 在中央区域采样，打印RGB和转换后的LAB
            r_sum = 0; g_sum = 0; b_sum = 0; count = 0
            for dy in range(-radius, radius, 4):
                y = scan_row + dy
                if y < 0 or y >= FRAME_H: continue
                for dx in range(-radius, radius, 4):
                    x = scan_col + dx
                    if x < 0 or x >= FRAME_W: continue
                    r = int(img_np[y, x, 0])
                    g = int(img_np[y, x, 1])
                    b = int(img_np[y, x, 2])
                    r_sum += r; g_sum += g; b_sum += b; count += 1

            r_avg = r_sum // count
            g_avg = g_sum // count
            b_avg = b_sum // count
            L, A, B = rgb_to_lab(r_avg, g_avg, b_avg)

            # 每30帧打印一次
            if int(fps.fps()) > 0 and int(fps.fps()) % 30 < 2:
                print(f"RGB=({r_avg},{g_avg},{b_avg})  LAB=({L},{A},{B})")

            # 画面显示
            img.draw_cross(scan_col, scan_row, color=(0, 255, 0), size=20, thickness=2)
            img.draw_circle(scan_col, scan_row, radius, color=(0, 255, 0), thickness=1)
            img.draw_string_advanced(10, 10, 25, f"RGB: ({r_avg},{g_avg},{b_avg})", color=(255, 255, 0))
            img.draw_string_advanced(10, 35, 25, f"LAB: ({L},{A},{B})", color=(0, 255, 255))
            img.draw_string_advanced(10, 60, 25, f"FPS: {int(fps.fps())}", color=(0, 255, 0))
            Display.show_image(img)

    except KeyboardInterrupt:
        print("user stop")
    except Exception as e:
        print(f"Exception: {e}")
    finally:
        camera_deinit()

if __name__ == "__main__":
    main()
