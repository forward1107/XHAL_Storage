import time, os

from machine import Pin
from media.display import *
from media.media import *

try:
    print("lcd_display_test")

    # =========================================================
    # 初始化 Display
    # =========================================================
    # 使用 JD9852 LCD，且输出到 CanMV IDE
    Display.init(Display.JD9852, to_ide=True)

    # =========================================================
    # 打开 LCD 背光（与 Camera 示例一致）
    # =========================================================
    lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    # =========================================================
    # 获取一个 Image Buffer 用于绘图
    # =========================================================
    img = image.Image(320, 240, image.RGB888)
    img.clear()

    img.draw_string_advanced(0, 0, 32, "RED, 你好世界~",   color=(255, 0, 0))
    img.draw_string_advanced(0, 40, 32, "GREEN, 你好世界~", color=(0, 255, 0))
    img.draw_string_advanced(0, 80, 32, "BLUE, 你好世界~",  color=(0, 0, 255))

    # =========================================================
    # 显示到 LCD + IDE
    # =========================================================
    Display.show_image(img)

    while True:
        os.exitpoint()
        time.sleep(1)

except KeyboardInterrupt:
    print("user stop")

except BaseException as e:
    print(f"Exception '{e}'")

finally:
    # 关闭显示
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
