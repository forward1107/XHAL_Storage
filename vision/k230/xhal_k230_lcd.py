"""
K230 LCD 显示 + 触摸输入 + 相机初始化
======================================================================
从 2025 电赛 E 题 k230_main_v3.py 提取并封装。

提供 K230 JD9852 LCD 驱动、触摸屏读取、相机初始化的封装接口。
注意：LCD 分辨率 320×240，Sensor 分辨率 640×480。

用法:
    from xhal_k230_lcd import camera_init, camera_deinit, \
        read_touch, lcd_show, draw_menu

    camera_init()
    lcd_show("MODE1", 30)
"""

import time
import os
from media.sensor import Sensor
from media.display import Display
from media.media import MediaManager
from machine import Pin, TOUCH
import image


# ==================== 画面参数 ====================

FRAME_W = 640
FRAME_H = 480
FRAME_CX = FRAME_W // 2
FRAME_CY = FRAME_H // 2
LCD_W = 320
LCD_H = 240


# ==================== 触摸事件常量 ====================

TOUCH_EVENT_MAP = {0: 'none', 1: 'up', 2: 'down', 3: 'move'}


# ==================== 全局状态 ====================

_sensor = None
_tp = None
_lcd_buf = None


# ==================== 相机 ====================

def camera_init(frame_w=FRAME_W, frame_h=FRAME_H,
                lcd_w=LCD_W, lcd_h=LCD_H):
    """
    初始化 K230 相机传感器和 LCD 显示。

    参数:
        frame_w: Sensor 输出宽度（默认 640）
        frame_h: Sensor 输出高度（默认 480）
        lcd_w:   LCD 宽度（默认 320）
        lcd_h:   LCD 高度（默认 240）
    """
    global _sensor, _lcd_buf, FRAME_W, FRAME_H, FRAME_CX, FRAME_CY

    # 更新全局画面参数
    FRAME_W = frame_w
    FRAME_H = frame_h
    FRAME_CX = frame_w // 2
    FRAME_CY = frame_h // 2

    _sensor = Sensor()
    _sensor.reset()
    _sensor.set_framesize(width=frame_w, height=frame_h)
    _sensor.set_pixformat(Sensor.RGB888)

    Display.init(Display.JD9852, width=lcd_w, height=lcd_h)
    MediaManager.init()

    lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
    lcd_backlight.value(1)

    _sensor.run()

    # 初始化 LCD 画布
    _lcd_buf = image.Image(lcd_w, lcd_h, image.RGB565)


def camera_deinit():
    """释放相机资源。"""
    global _sensor
    if _sensor:
        _sensor.stop()
        Display.deinit()
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        MediaManager.deinit()
        _sensor = None


def get_sensor():
    """获取 sensor 句柄。"""
    return _sensor


def snapshot():
    """拍一帧。"""
    if _sensor:
        return _sensor.snapshot()
    return None


# ==================== 触摸 ====================

def touch_init():
    """初始化触摸屏。"""
    global _tp
    _tp = TOUCH(0)


def read_touch():
    """
    读取触摸事件。

    返回:
        (x, y, event) 元组:
            x, y — 触摸坐标（已翻转 Y，与图像坐标对齐）
            event — 事件类型: 1=up, 2=down, 3=move
        None — 无触摸事件
    """
    global _tp
    if _tp is None:
        return None

    p = _tp.read(1)
    if p == () or p is None:
        return None
    pt = p[0]
    if pt.event == 0:
        return None

    # 翻转 Y: touch 坐标 → 图像坐标
    return (pt.x, LCD_H - pt.y, pt.event)


# ==================== LCD 显示 ====================

def lcd_show(mode, fps_val, target_info=''):
    """
    在 320×240 LCD 上绘制简洁状态 UI。

    布局:
        - 左上角: 模式名
        - 右上角: FPS
        - 中左:   目标信息
        - 居中:   半透明靶心十字
        - 右上角: 红色退出按钮

    参数:
        mode:       模式字符串（如 "MODE1"）
        fps_val:    FPS 数值
        target_info: 可选目标信息字符串
    """
    global _lcd_buf

    _lcd_buf.clear()
    # 深灰背景
    _lcd_buf.draw_rectangle(0, 0, LCD_W, LCD_H,
                             color=(10, 10, 10), fill=True)

    # 模式名 + FPS
    _lcd_buf.draw_string_advanced(10, 10, 30, "%s" % mode,
                                   color=(0, 255, 0))
    _lcd_buf.draw_string_advanced(LCD_W - 100, 10, 20,
                                   "FPS:%d" % fps_val,
                                   color=(255, 255, 0))

    # 目标信息
    if target_info:
        _lcd_buf.draw_string_advanced(10, 50, 16, target_info,
                                       color=(200, 200, 200))

    # 靶心指示框（居中十字）
    _lcd_buf.draw_cross(LCD_W // 2, LCD_H // 2,
                         color=(50, 50, 50), size=20, thickness=1)

    # 右上角退出按钮
    _lcd_buf.draw_rectangle(LCD_W - 70, 5, 65, 30,
                             color=(200, 0, 0), fill=True)
    _lcd_buf.draw_string_advanced(LCD_W - 60, 10, 20, "退出",
                                   color=(255, 255, 255))

    Display.show_image(_lcd_buf)


# ==================== 主菜单 ====================

def draw_menu(img=None):
    """
    在主 LCD 上绘制三模式选择菜单。

    包含:
        MODE 1: 自由标定追踪
        MODE 2: 恢复位置微调
        MODE 3: 快速追踪
        底部:   释放电机按钮

    参数:
        img: 可选图像对象，为 None 则使用内部缓冲
    """
    if img is None:
        img = image.Image(LCD_W, LCD_H, image.RGB565)

    img.clear()

    # 标题
    img.draw_string_advanced(50, 10, 30, "Target Tracker",
                              color=(255, 255, 0))
    img.draw_string_advanced(50, 45, 16, "V3.0 - Touch to select",
                              color=(200, 200, 200))

    # 模式 1
    img.draw_rectangle(20, 80, 280, 40, color=(0, 128, 0), fill=True)
    img.draw_string_advanced(40, 88, 24, "MODE 1: 自由标定追踪",
                              color=(255, 255, 255))

    # 模式 2
    img.draw_rectangle(20, 130, 280, 40, color=(128, 0, 0), fill=True)
    img.draw_string_advanced(40, 138, 24, "MODE 2: 恢复位置微调",
                              color=(255, 255, 255))

    # 模式 3
    img.draw_rectangle(20, 180, 280, 40, color=(0, 0, 128), fill=True)
    img.draw_string_advanced(40, 188, 24, "MODE 3: 快速追踪",
                              color=(255, 255, 255))

    # 版本号
    img.draw_string_advanced(LCD_W - 80, 5, 16, "v3.0",
                              color=(100, 100, 100))

    # 释放电机按钮
    img.draw_rectangle(180, 225, 130, 12, color=(120, 0, 0), fill=True)
    img.draw_string_advanced(182, 226, 12, "释放电机",
                              color=(255, 200, 200))
    img.draw_string_advanced(LCD_W - 80, 5, 16, "v3.0",
                              color=(100, 100, 100))

    Display.show_image(img)
    return img


def check_exit_touch(t, lcd_w=LCD_W):
    """
    检查触摸点是否命中右上角退出区域。

    参数:
        t:      read_touch() 的返回值 (x, y, event)
        lcd_w:  LCD 宽度（用于计算退出区位置）

    返回:
        True — 触摸在退出区（y < 40 且 x > LCD_W - 60）
        False — 不在退出区
    """
    if t is None:
        return False
    x, y, event = t
    return event == 1 and y < 40 and x > lcd_w - 60
