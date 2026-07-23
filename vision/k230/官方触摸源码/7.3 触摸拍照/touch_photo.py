# 触摸拍照 示例

'''
K230视觉模块(WonderMK)屏幕：jd9852（单点触摸屏）
分辨率：320x240

说明：1.本示例实时点击触摸屏保存实时图片至指定路径
    2.TOUCH库(触摸屏)API参考:
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/machine/K230_CanMV_TOUCH%E6%A8%A1%E5%9D%97API%E6%89%8B%E5%86%8C.html#touch-api
    3.image库(图像处理)API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/openmv/image.html#api
'''

import uos
import sys
import time
from media.sensor import Sensor
from media.display import Display
from media.media import MediaManager
from machine import Pin
from machine import TOUCH

DISPLAY_WIDTH = 320
DISPLAY_HEIGHT = 240

sensor = Sensor()
sensor.reset()
#确认图像传感器获取图像像素（不能大于显示屏像素）
sensor.set_framesize(width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT)
sensor.set_pixformat(Sensor.RGB565)

Display.init(Display.JD9852, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)
MediaManager.init()
sensor.run()

#如果图像输出设备为LCD屏，在显示前打开屏幕背光灯
lcd_backlight = Pin(25,Pin.OUT, pull=Pin.PULL_NONE, drive=7)
lcd_backlight.value(1)

# 初始化触摸对象并读取触摸事件
tp = TOUCH(0)

# 保存照片的目录
save_dir = "/sdcard"

'''
brief:确认路径是否存在，若不存在则直接创建该路径
param: path-路径字符串
'''
def ensure_dir_exists(path):
    try:
        uos.listdir(path)
    except OSError:
        print("目录 {} 不存在，正在创建...".format(path))
        uos.mkdir(path)
        print("目录 {} 创建完成".format(path))

#确认照片保存路径存在，若没有则直接创建
ensure_dir_exists(save_dir)

while True:
    #从图像传感器捕获一帧实时图像
    img = sensor.snapshot()
    #绘制“拍摄”图标
    img.draw_circle(DISPLAY_WIDTH-50, DISPLAY_HEIGHT//2, 25, color=(255, 255, 255), thickness=1, fill=True)
    img.draw_circle(DISPLAY_WIDTH-50, DISPLAY_HEIGHT//2, 40, color=(200, 200, 200), thickness=10)

    #获取触摸屏实时检测到的1个触点坐标
    p = tp.read(1)
    if p != ():
        print(p)
        x, y, event = p[0].x, p[0].y, p[0].event

        #将 Touch触摸屏库坐标系 转换为 image图像坐标系
        x = x
        y = DISPLAY_HEIGHT - y

        #event:{0:'none',1:'up',2:'down',3:'move'}
        #触摸事件为down（手指刚触摸屏幕）、move（手指在屏幕上移动）
        if event == 2 or event == 3:
            #在触点处绘制一个十字标记
            img.draw_cross(x, y, color=(255, 0, 0), size=10, thickness=6)

        #触点在“拍摄”按钮范围内，触摸事件为down（手指刚触摸屏幕）
        if (DISPLAY_WIDTH-40) - 40 < x < (DISPLAY_WIDTH-40) + 40 and DISPLAY_HEIGHT//2 - 40 < y < DISPLAY_HEIGHT//2 + 40 and event == 2:
            timestamp = time.ticks_ms()
            filename = "{}/photo_{}.jpg".format(save_dir, timestamp)


            img = sensor.snapshot()
            img.save(filename)
            print("照片已保存:", filename)
            time.sleep(1)

    # 显示实时图像
    Display.show_image(img)
