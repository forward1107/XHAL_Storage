# Camera Example

'''
K230视觉模块(WonderMK)图像传感器：GC2093
GC2093需选择不大于屏幕分辨率的输出格式

K230视觉模块(WonderMK)屏幕：jd9852
分辨率：320x240

说明：1.本示例打开摄像头，获取 3 个通道的图像并显示在 LCD 屏与CanMV-IDE上
    2.通道 0 采集 320x240（QVGA） 分辨率的视频流（绑定到LAYER_VIDEO1层）
    3.通道 1/2 循环采集 64x64(B64X64)、88x72(QQCIF) 分辨率的图像帧（绑定到LAYER_OSD1层）并叠加在通道 0 的图像上
    4.display库API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/mpp/K230_CanMV_Display%E6%A8%A1%E5%9D%97API%E6%89%8B%E5%86%8C.html#display-api
    5.sensor库API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/mpp/K230_CanMV_Sensor%E6%A8%A1%E5%9D%97API%E6%89%8B%E5%86%8C.html#sensor-api
'''

import time, os, sys

from machine import Pin
from media.sensor import *
from media.display import *
from media.media import *

sensor = None

try:
    print("camera_test")

    # construct a Sensor object with default configure
    sensor = Sensor()

    # sensor reset
    sensor.reset()

    # set hmirror
    # sensor.set_hmirror(False)
    # sensor vflip
    # sensor.set_vflip(False)

    # set chn0 output size
    sensor.set_framesize(width = 320, height = 240)
    # set chn0 output format
    sensor.set_pixformat(Sensor.YUV420SP)

    # bind sensor chn0 to display layer video 1
    bind_info = sensor.bind_info()
    Display.bind_layer(**bind_info, layer = Display.LAYER_VIDEO1)

    # set chn1 output format
    # QQCIF：88x72
    sensor.set_framesize(Sensor.QQCIF, chn = CAM_CHN_ID_1)
    sensor.set_pixformat(Sensor.RGB888, chn = CAM_CHN_ID_1)

    # set chn2 output format
    # B64X64：64x64
    sensor.set_framesize(Sensor.B64X64, chn = CAM_CHN_ID_2)
    sensor.set_pixformat(Sensor.RGB565, chn = CAM_CHN_ID_2)

    # use hdmi as display output
    Display.init(Display.JD9852, to_ide = True, osd_num = 2)

    # 初始化 LCD屏 和 IDE 输出显示，若屏幕无法点亮，请参考 API 文档中的 K230_CanMV_Display 模块 API 手册进行配置
    # 打开LCD屏背光灯
    lcd_backlight = Pin(25,Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    # sensor start run
    sensor.run()

    while True:
        os.exitpoint()

        img = sensor.snapshot(chn = CAM_CHN_ID_1)
        Display.show_image(img, alpha = 128)

        img = sensor.snapshot(chn = CAM_CHN_ID_2)
        Display.show_image(img, x = 320 - 64, layer = Display.LAYER_OSD1)

except KeyboardInterrupt as e:
    print("user stop: ", e)
except BaseException as e:
    import sys
    sys.print_exception(e)
finally:
    # sensor stop run
    if isinstance(sensor, Sensor):
        sensor.stop()
    # deinit display
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    # release media buffer

