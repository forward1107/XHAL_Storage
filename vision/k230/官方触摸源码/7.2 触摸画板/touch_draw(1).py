# 触摸屏触摸绘画 示例

'''
K230视觉模块(WonderMK)屏幕：jd9852（单点触摸屏）
分辨率：320x240

说明：1.本示例将屏幕作为画板进行触摸绘画
    2.TOUCH库(触摸屏)API参考:
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/machine/K230_CanMV_TOUCH%E6%A8%A1%E5%9D%97API%E6%89%8B%E5%86%8C.html#touch-api
    3.image库(图像处理)API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/openmv/image.html#api
    4.在touch库中，屏幕左下角为原点，x轴向右，y轴向上； 在image库中，屏幕左上角为原点，x轴向右，y轴向下。
'''

import time, os, sys, urandom
from media.display import *
from media.media import *
from machine import Pin
from machine import TOUCH
from collections import namedtuple

# 屏幕大小
DISPLAY_WIDTH = 320
DISPLAY_HEIGHT = 240

# 绘图区域大小（画布）
CANVAS_X = 0
CANVAS_Y = 100   # 从屏幕image （0，100） 开始绘画区域

CANVAS_W = 320 - CANVAS_X
CANVAS_H = 240 - CANVAS_Y

Touch_event = {'none':0,'up':1,'down':2,'move':3}

Point = namedtuple("Point", ["x", "y", "event"])

try:
    # 初始化显示器
    Display.init(Display.JD9852, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, to_ide=True)

    #如果图像输出设备为LCD屏，在显示前打开屏幕背光灯
    lcd_backlight = Pin(25,Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    # 初始化媒体管理器
    MediaManager.init()

    # --- 两张图像 ---
    ui_img = image.Image(DISPLAY_WIDTH, DISPLAY_HEIGHT, image.RGB565)   # 全屏UI层
    canvas_img = image.Image(CANVAS_W, CANVAS_H, image.RGB565)          # 绘画层

    background_color = (255, 255, 255)
    #清空绘画图层
    canvas_img.clear()
    #在绘画图层上绘制与屏幕分辨率相同的，白色背景色的矩形作为背景
    #fill: 设置为 True 时，将填充矩形内部
    canvas_img.draw_rectangle(0, 0, CANVAS_W, CANVAS_H, color=background_color, fill=True)

    # 颜色与画笔
    base_color_1 = (0, 255, 0)  # 绿色
    base_color_2 = (255, 0, 0)  # 红色
    current_color = base_color_1 # 初始颜色
    brush_size = 10 # 笔刷尺寸

    # UI 按钮与滑杆区域（x, y, w, h）
    color_button_area = (0, 0, 115, 50)
    eraser_button_area = (115, 0, 115, 50)
    clear_button_area = (230, 0, 90, 50)
    slider_area = (0, 50, 185, 50)
    save_button_area = (250, 50, 70, 50)

    #禁止绘画区域，专用于UI图标显示，在此区域的触摸绘制无效
    forbidden_draw_areas = [
        clear_button_area,
        color_button_area,
        save_button_area,
        eraser_button_area,
        slider_area
    ]

    # 实例化TOUCH设备0，使用系统自带的触摸CST328
    tp = TOUCH(0)
    last_point = None
    eraser_mode = False

    #滑杆圆形推钮的在滑杆上的位置值，默认居中（0-255)
    threshold_value = 128

    # --- UI 绘制函数 ---

    '''
    brief:绘制功能按钮通用函数
    param: x-起始x坐标(左上方) y-起始y坐标(左上方) w-宽度 h-高度 text-显示文本 bg_color-图标背景色 text_color-文本颜色
    '''
    def draw_button(x, y, w, h, text, bg_color, text_color):
        #绘制图标色块(fill: 设置为 True 时，将填充矩形内部)
        ui_img.draw_rectangle(x, y, w, h, color=bg_color, fill=True)
        #绘制图标文字（字体大小16）
        # (w - len(text) * 16)： 按钮图标除去文字显示部分(默认单字宽16)以外的空白部分（左侧+右侧）宽度
        # x + (w - len(text) * 16) // 2： 确保文字居中显示
        ui_img.draw_string_advanced(x + (w - len(text) * 16) // 2, y + (h - 16) // 2, 16,
                                    text, color=text_color)

    '''
    brief:“清除”按钮图标绘制 （图标背景：红 图标文字：白）
    '''
    def draw_clear_button():
        draw_button(*clear_button_area, "清除", (255, 0, 0), (255, 255, 255))

    '''
    brief:“随机”按钮(颜色选择)图标绘制 （图标背景：黄 图标文字：黑）
    '''
    def draw_color_buttons():
        x, y, w, h = color_button_area
        ui_img.draw_rectangle(x, y, w, h, color=(255, 255, 0), fill=True)
        ui_img.draw_circle(x + 10, y + h // 2, 5,
                           color=current_color, thickness=1, fill=True)
        ui_img.draw_string_advanced(x + 18, y + (h - 16) // 2, 16,
                                    "随机", color=(0, 0, 0))

    '''
    brief:“保存”按钮图标绘制 （图标背景：蓝 图标文字：白）
    '''
    def draw_save_button():
        draw_button(*save_button_area, "保存", (0, 128, 255), (255, 255, 255))

    '''
    brief:“橡皮擦”按钮图标绘制 （图标背景：灰-橡皮擦功能OFF / 青蓝-橡皮擦功能ON 图标文字：白）
    '''
    def draw_eraser_button():
        bg = (0, 200, 200) if eraser_mode else (128, 128, 128)
        text = "橡皮擦 ON" if eraser_mode else "橡皮擦 OFF"
        draw_button(*eraser_button_area, text, bg, (255, 255, 255))

    '''
    brief:颜色混合函数，将两种基础颜色按指定的比例混合
    param: base1-基础色1 base2-基础色2 threshold-混合比例（0-255，越小混合色越接近基础色1，反之越接近基础色2）
    '''
    def apply_threshold_color(base1, base2, threshold):
        r = base1[0] + (base2[0] - base1[0]) * threshold / 255
        g = base1[1] + (base2[1] - base1[1]) * threshold / 255
        b = base1[2] + (base2[2] - base1[2]) * threshold / 255
        return (int(r), int(g), int(b))

    '''
    brief:滑杆图标绘制（滑杆用于手动调节实时画笔颜色）
    '''
    def draw_slider():
        x, y, w, h = slider_area
        # 绘制滑杆色块
        ui_img.draw_rectangle(x+10, y + h // 3, w, h // 3,
                              color=(200, 200, 200), fill=True)

        # 确定滑杆推钮的实时坐标
        knob_x = x + int((threshold_value / 255) * w) + 10
        knob_y = y + h // 2
        # 根据用户指定的混合比例计算混合两种基础颜色（红+绿），得到混合色
        knob_color = apply_threshold_color(base_color_1, base_color_2, threshold_value)
        # 绘制滑杆上的可拖动的圆形推钮图标，图标颜色与实时混合色一致
        ui_img.draw_circle(knob_x, knob_y, 15, color=knob_color, fill=True)

        # 绘制滑杆一侧的“颜色混合比例数值”字符串
        txt = f'{threshold_value}'
        ui_img.draw_string_advanced(x + w + 25, y + (h - 16) // 2, 16,
                                    txt, color=(0, 0, 0))

    # --- UI 交互 ---

    '''
    brief:判断触摸屏触点是否在某一个按钮图标内
    param: x, y-触点坐标 area-按钮图标的（x, y, w, h）信息
    '''
    def is_in_area(x, y, area):
        #解包按键图标信息
        ax, ay, aw, ah = area
        #分别判断触点x轴坐标是否在按钮图标的x轴范围内 、 y轴坐标是否在按钮图标的y轴范围内
        return ax <= x <= ax + aw and ay <= y <= ay + ah

    '''
    brief:检测“随机”按钮是否有被触碰，若有则选择随机画笔颜色
    param: x, y-触点坐标
    '''
    def select_color(x, y):
        global current_color, eraser_mode
        if is_in_area(x, y, color_button_area):
            eraser_mode = False
            current_color = (urandom.getrandbits(8),
                             urandom.getrandbits(8),
                             urandom.getrandbits(8))
            print(f"随机颜色 {current_color}")

    '''
    brief:检测“清除”按钮是否有被触碰，若有则清空绘画层画布
    param: x, y-触点坐标
    '''
    def check_clear_button(x, y):
        if is_in_area(x, y, clear_button_area):
            canvas_img.draw_rectangle(0, 0, CANVAS_W, CANVAS_H,
                                      color=background_color, fill=True)
            print("画布已清空为白色背景")

    '''
    brief:检测“保存”按钮是否有被触碰，若有则将绘画层画布以jpg格式保存至指定路径
    param: x, y-触点坐标
    '''
    def check_save_button(x, y):
        if is_in_area(x, y, save_button_area):
            filename = '/sdcard/1.jpg'
            canvas_img.save(filename)
            print(f"图像保存至 {filename}")

    '''
    brief:检测“橡皮擦”按钮是否有被触碰，若有则切换 橡皮擦模式
    param: x, y-触点坐标
    '''
    def check_eraser_button(x, y):
        global eraser_mode
        if is_in_area(x, y, eraser_button_area):
            eraser_mode = not eraser_mode
            print(f"橡皮擦模式 {'开启' if eraser_mode else '关闭'}")

    '''
    brief:检测“滑杆”按钮是否有被触碰，若有则调整 滑杆推钮位置 及 颜色混合比例值
    param: x, y-触点坐标
    '''
    def check_slider_touch(x, y):
        global threshold_value, current_color
        if is_in_area(x, y, slider_area):
            #解包滑杆区域起始坐标与宽高度
            sx, sy, sw, sh = slider_area
            relative_x = min(max(0, x - sx), sw)
            new_threshold = int((relative_x / sw) * 255)
            if new_threshold != threshold_value:
                threshold_value = new_threshold
                if not eraser_mode:
                    current_color = apply_threshold_color(base_color_1, base_color_2, threshold_value)

                print(f"阈值调整为 {threshold_value}")

    # --- 画布绘制 ---
    '''
    brief:用于画布自由绘画
    param: last_point, current_point-上轮/本轮触点坐标
    '''
    def draw_line_between_points(last_point, current_point):
        global current_color
        if eraser_mode:
            draw_color = background_color
        else:
            draw_color = current_color

        if last_point is not None:
            dx = current_point.x - last_point.x
            dy = current_point.y - last_point.y
            dist = (dx * dx + dy * dy) ** 0.5
            if dist > 30:
                return
            min_dist = 10
            if dist > min_dist:
                steps = int(dist // min_dist)
                for i in range(1, steps + 1):
                    nx = last_point.x + i * dx / (steps + 1)
                    ny = last_point.y + i * dy / (steps + 1)
                    if 0 <= nx < CANVAS_W and 0 <= ny < CANVAS_H:
                        canvas_img.draw_circle(int(nx), int(ny), brush_size,
                                               color=draw_color, thickness=3, fill=True)

        if 0 <= current_point.x < CANVAS_W and 0 <= current_point.y < CANVAS_H:
            canvas_img.draw_circle(current_point.x, current_point.y,
                                   brush_size, color=draw_color, thickness=3, fill=True)

    # --- 主循环 ---
    while True:
        os.exitpoint()
        #获取触摸屏实时检测到的1个触点坐标
        p = tp.read(1)

        #p非空，表明当前确实有触摸屏幕
        if p != ():
            #依次获取p中存放的每一个触点数据，并将该触点解包至x、y
            for point in p:
                x, y, event = point.x, point.y, point.event
                print(point.event)

                #将 Touch触摸屏库坐标系 转换为 image图像坐标系
                x = x
                y = DISPLAY_HEIGHT - y

                # 检测到“up”触摸事件，此时手指完成触碰并从屏幕上拿开（避免手指在屏幕上未拿开时持续多次激活“按钮”功能）
                if event == Touch_event.get('up') :
                    # UI 交互
                    select_color(x, y)
                    check_clear_button(x, y)
                    check_save_button(x, y)
                    check_eraser_button(x, y)

                # 滑杆图标同时可在“up”、“move”、“down”触摸事件下工作
                check_slider_touch(x, y)

                # 画布区域 (触摸点减去偏移量 CANVAS_Y)
                if y >= CANVAS_Y:
                    # 将屏幕的 image图像坐标系坐标 转换为 画布图层内的相对坐标系坐标
                    cp = Point(x, y - CANVAS_Y, event)
                    draw_line_between_points(last_point, cp)
                    last_point = cp
                else:
                    last_point = None
        else:
            last_point = None

        # 每次刷新 UI 层
        ui_img.clear()
        ui_img.draw_rectangle(0, 0, DISPLAY_WIDTH, CANVAS_Y,
                              color=(230, 230, 230), fill=True)  # UI背景
        draw_clear_button()
        draw_color_buttons()
        draw_save_button()
        draw_eraser_button()
        draw_slider()

        # 把 canvas(绘画图层) 画到 ui_img（UI图层） 的 (0,100) 区域
        ui_img.draw_image(canvas_img, CANVAS_X, CANVAS_Y)

        # 显示最终合成图
        Display.show_image(ui_img)
        time.sleep_ms(10)

except KeyboardInterrupt:
    print("用户中断程序")
except BaseException as e:
    print(f"异常: {e}")
finally:
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
