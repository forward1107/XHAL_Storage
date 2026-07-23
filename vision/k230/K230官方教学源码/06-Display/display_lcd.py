'''
K230视觉模块(WonderMK)屏幕：jd9852
分辨率：320x240

说明：1.本示例分别将图像并显示在 LCD 屏及CanMV-IDE上
    2.K230 可选择配备 1 路 MIPI-DSI（1x4 lane）驱动 MIPI 屏幕，将图像显示其上
    3.display库API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/mpp/K230_CanMV_Display%E6%A8%A1%E5%9D%97API%E6%89%8B%E5%86%8C.html#display-api
    4.image库(图像处理)API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/openmv/image.html#api
'''

import time, os, urandom, sys

from machine import Pin
from media.display import *
from media.media import *

DISPLAY_WIDTH = ALIGN_UP(320, 16)
DISPLAY_HEIGHT = 240

def display_test():
    print("display test")

    # create image for drawing
    img = image.Image(DISPLAY_WIDTH, DISPLAY_HEIGHT, image.ARGB8888)

    # use lcd as display output
    Display.init(Display.JD9852, width = DISPLAY_WIDTH, height = DISPLAY_HEIGHT, to_ide = True)

    # 初始化 LCD屏 和 IDE 输出显示，若屏幕无法点亮，请参考 API 文档中的 K230_CanMV_Display 模块 API 手册进行配置
    # 打开LCD屏背光灯
    lcd_backlight = Pin(25,Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    try:
        while True:
            img.clear()
            for i in range(10):
                x = (urandom.getrandbits(11) % img.width())
                y = (urandom.getrandbits(11) % img.height())
                r = (urandom.getrandbits(8))
                g = (urandom.getrandbits(8))
                b = (urandom.getrandbits(8))
                size = (urandom.getrandbits(30) % 64) + 32
                # If the first argument is a scaler then this method expects
                # to see x, y, and text. Otherwise, it expects a (x,y,text) tuple.
                # Character and string rotation can be done at 0, 90, 180, 270, and etc. degrees.
                img.draw_string_advanced(x,y,size, "Hello，你好！！！", color = (r, g, b),)

            # draw result to screen
            Display.show_image(img)

            time.sleep(1)
            os.exitpoint()
    except KeyboardInterrupt as e:
        print("user stop: ", e)
    except BaseException as e:
        import sys
        sys.print_exception(e)

    # deinit display
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)

if __name__ == "__main__":
    os.exitpoint(os.EXITPOINT_ENABLE)
    display_test()
