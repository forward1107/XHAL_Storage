# 触摸屏触点检测 示例

'''
K230视觉模块(WonderMK)屏幕：jd9852（单点触摸屏）
分辨率：320x240

说明：1.本示例实时读取触摸屏检测到的触点坐标、触摸事件，并以字符串形式打印至LCD屏
    2.TOUCH库(触摸屏)API参考:
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/machine/K230_CanMV_TOUCH%E6%A8%A1%E5%9D%97API%E6%89%8B%E5%86%8C.html#touch-api
    3.image库(图像处理)API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/openmv/image.html#api
'''

from machine import Pin
from machine import TOUCH
import time
from media.display import Display
from media.media import MediaManager
import image

# 初始化显示器(示例按LCD模式)
DISPLAY_WIDTH = 640
DISPLAY_HEIGHT = 480

Touch_event = {0:'none',1:'up',2:'down',3:'move'}

Display.init(Display.JD9852, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)
MediaManager.init()

# 如果图像输出设备为LCD屏，在显示前打开屏幕背光灯
lcd_backlight = Pin(25,Pin.OUT, pull=Pin.PULL_NONE, drive=7)
lcd_backlight.value(1)

# 创建图像画布
img = image.Image(DISPLAY_WIDTH, DISPLAY_HEIGHT, image.RGB565)
red = (255, 0, 0)

# 实例化TOUCH设备0，使用系统自带的触摸CST328
tp = TOUCH(0)

try:
    while True:
        p = tp.read()
        # 读取所有触摸点，以若干touch_info对象组成的列表返回

        #刷新图像画布，清空之前的内容
        img.clear()

        if p != ():
        # 判断返回列表是否为空（是否被触摸）
            for i, point in enumerate(p):
                #用于LCD显示，格式：x坐标+y坐标+触摸事件
                text = f'x{i}={point.x} y{i}={point.y} {Touch_event[p[i].event]}'
                #用于IDE打印，格式：时间戳+x坐标+y坐标+触摸事件
                print(str(p[i].timestamp)+':', 'x'+str(i)+'=',p[i].x, 'y'+str(i)+'=',p[i].y, Touch_event[p[i].event])

                # 在屏幕左上方依次向下显示（在图像上绘制字符串）
                img.draw_string_advanced(10, 30 + i*40, 30, text, color=red, scale=3)

        Display.show_image(img)
        time.sleep_ms(50)

except KeyboardInterrupt:
    pass
finally:
    Display.deinit()
    MediaManager.deinit()

