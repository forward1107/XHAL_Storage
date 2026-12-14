# 阈值调试工具 v2 - 实时显示二值化掩码（无需GPIO）
# 用四个区域显示不同阈值效果，看哪个能命中目标

import time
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

# ====== 4 个测试阈值 ======
# 你调的值
YOURS  = (52, 100, 11, 56, -48, -35)
# 宽蓝紫（A和B都覆盖广）
WIDE   = (30, 100, -50, 80, -70, -20)
# 极宽（覆盖几乎所有蓝色~紫色~红色）
SUPER  = (20, 100, -60, 100, -80, 80)
# 纯亮度（忽略颜色，只挑亮的部分）
BRIGHT = (70, 100, -128, 127, -128, 127)

THRESHOLDS = [YOURS, WIDE, SUPER, BRIGHT]
NAMES = ["Yours", "Wide", "SuperWide", "BrightOnly"]

def main():
    print("=== 阈值调试工具 v2 ===")
    for i, t in enumerate(THRESHOLDS):
        print(f"  {NAMES[i]}: {t}")
    camera_init()
    fps = time.clock()

    try:
        while True:
            fps.tick()
            img = sensor.snapshot()
            h, w = FRAME_H, FRAME_W

            # 分成4个区域，每个显示不同阈值的二值图
            for i, (t, name) in enumerate(zip(THRESHOLDS, NAMES)):
                # 复制一小块 roi 做二值化
                roi_w = w // 4
                roi_h = 100
                roi_x = i * roi_w
                roi_y = h - roi_h - 10
                
                # 裁剪ROI
                roi = img.copy(roi=(roi_x, 0, roi_w, h - roi_h - 10))
                roi.binary([t])
                
                # 统计白色比例
                stats = roi.get_statistics()
                white_ratio = stats.mean() / 255.0 * 100
                
                # 把二值图放到底部
                img.draw_image(roi, roi_x, roi_y, roi_w, roi_h)
                img.draw_rectangle(roi_x, roi_y, roi_w, roi_h, color=(255, 255, 255), thickness=1)
                img.draw_string_advanced(roi_x + 5, roi_y + 2, 20,
                    f"{name}:{white_ratio:.0f}%", color=(255, 255, 0))

            # 顶栏显示 FPS
            img.draw_string_advanced(10, 10, 30,
                f"FPS: {int(fps.fps())}", color=(0, 255, 0))

            Display.show_image(img)

    except KeyboardInterrupt:
        print("user stop")
    except Exception as e:
        print(f"Exception: {e}")
    finally:
        camera_deinit()

if __name__ == "__main__":
    main()
