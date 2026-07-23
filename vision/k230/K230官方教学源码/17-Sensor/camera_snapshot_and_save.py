# Camera Example
#
# Note: You will need an SD card to run this example.
#
# You can start camera preview and capture yuv image.

'''
K230视觉模块(WonderMK)图像传感器：GC2093
GC2093需选择不大于屏幕分辨率的输出格式

K230视觉模块(WonderMK)屏幕：jd9852
分辨率：320x240

说明：1.本示例打开摄像头，持续获取 3 个通道的图像并保存至SD卡
    2.通道 0 循环采集 320x240（QVGA） 分辨率的视频流（绑定到LAYER_VIDEO1层），显示在 LCD 屏与CanMV-IDE上，以YUV420SP(.yuv420sp)格式保存
    3.通道 1/2 循环采集 640x480(VGA)、1920x1080(FHD) 分辨率的图像帧,分别以RGB888(.rgb888) 、 RGBP888(.rgb888p)格式保存
    4.sensor库API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/mpp/K230_CanMV_Sensor%E6%A8%A1%E5%9D%97API%E6%89%8B%E5%86%8C.html#sensor-api
'''

import time, os, sys

from machine import Pin
from media.sensor import *
from media.display import *
from media.media import *

# save image raw data, use 7yuv to preview
'''
brief: 根据图像对象的格式，确定保存文件的文件后缀，并构建保存文件命名及路径，随后保存至SD卡对应路径
param: img-图像对象  chn-图像传感器通道号
'''
def save_img(img, chn):
    #根据img的图像格式确定保存文件的文件后缀
    if img.format() == image.YUV420:
        suffix = "yuv420sp"
    elif img.format() == image.RGB888:
        suffix = "rgb888"
    elif img.format() == image.RGBP888:
        suffix = "rgb888p"
    else:
        suffix = "unkown"

    #构建保存文件命名及路径
    filename = f"/sdcard/camera_chn_{chn:02d}_{img.width()}x{img.height()}.{suffix}"
    print("save capture image to file:", filename)

    #保存至SD卡对应路径
    img.save(filename)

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

    # set chn0 output size, 320x240
    sensor.set_framesize(Sensor.QVGA)
    # set chn0 output format
    sensor.set_pixformat(Sensor.YUV420SP)
    # bind sensor chn0 to display layer video 1
    bind_info = sensor.bind_info()
    Display.bind_layer(**bind_info, layer = Display.LAYER_VIDEO1)

    #通道1、通道2的图像帧不会显示在LCD屏，因此这两路图像的分辨率无需受到LCD屏分辨率限制
    # set chn1 output format
    sensor.set_framesize(width = 640, height = 480, chn = CAM_CHN_ID_1)
    sensor.set_pixformat(Sensor.RGB888, chn = CAM_CHN_ID_1)

    # set chn2 output format
    sensor.set_framesize(Sensor.FHD, chn = CAM_CHN_ID_2)
    sensor.set_pixformat(Sensor.RGBP888, chn = CAM_CHN_ID_2)

    # use LCD as display output
    Display.init(Display.JD9852, to_ide = True)

    # 初始化 LCD屏 和 IDE 输出显示，若屏幕无法点亮，请参考 API 文档中的 K230_CanMV_Display 模块 API 手册进行配置
    # 打开LCD屏背光灯
    lcd_backlight = Pin(25,Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    # sensor start run
    sensor.run()

    # drop 100 frames
    # 先默认从0号通道捕获100帧图像随后丢弃不保存，确保：1.最终拍摄效果稳定 2.便于用户有时间调整拍摄角度
    for i in range(100):
        sensor.snapshot()

    # snapshot and save
    # 分别在图像传感器(GC2093)的3个通道采集图像帧并保存至SD卡
    img = sensor.snapshot(chn = CAM_CHN_ID_0)
    save_img(img, 0)

    img = sensor.snapshot(chn = CAM_CHN_ID_1)
    save_img(img, 1)

    img = sensor.snapshot(chn = CAM_CHN_ID_2)
    save_img(img, 2)

except KeyboardInterrupt as e:
    print(f"user stop")
except BaseException as e:
    print(f"Exception '{e}'")
finally:
    # sensor stop run
    if isinstance(sensor, Sensor):
        sensor.stop()
    # deinit display
    Display.deinit()

    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)

    # release media buffer

