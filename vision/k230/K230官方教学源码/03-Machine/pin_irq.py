'''
说明：1.本示例开启连接到模块B按键引脚的引脚中断功能，当按键按下再松开，电平被拉低再拉高，引脚检测到电平上升沿，触发执行中断回调
    2.Pin库API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/machine/K230_CanMV_Pin%E6%A8%A1%E5%9D%97API%E6%89%8B%E5%86%8C.html#pin-api
    3.中断触发模式：IRQ_FALLING: 下降沿触发
                 IRQ_RISING: 上升沿触发
                 IRQ_LOW_LEVEL: 低电平触发
                 IRQ_HIGH_LEVEL: 高电平触发
                 IRQ_BOTH: 边沿触发
'''
from machine import Pin
from machine import FPIOA

import time

KEY_GPIO = 21

def callback(pin):
    print("=====irq trigger!=====")

fpioa = FPIOA()

fpioa.set_function(KEY_GPIO, FPIOA.GPIO21)
pin_intr = Pin(21, Pin.IN, pull=Pin.PULL_UP, drive=7)

pin_intr.irq(trigger=Pin.IRQ_RISING, handler=callback)

while True:
    print("Nothing happened.")
    time.sleep_ms(100)

