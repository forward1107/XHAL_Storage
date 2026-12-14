# JD9852 LCD + touch minimal verify, based on official touch demos and k230_main_v3.py.
# If this file is still black on the module LCD, the problem is not the PID/menu code;
# it is LCD driver/init/backlight/environment.

from media.display import *
from media.media import *
from machine import Pin, TOUCH
import image
import time

LCD_W = 320
LCD_H = 240
Touch_event = {0:'none', 1:'up', 2:'down', 3:'move'}

Display.init(Display.JD9852, width=LCD_W, height=LCD_H)
MediaManager.init()

lcd_backlight = Pin(25, Pin.OUT, pull=Pin.PULL_NONE, drive=7)
lcd_backlight.value(1)
time.sleep_ms(100)

img = image.Image(LCD_W, LCD_H, image.RGB565)
tp = TOUCH(0)
count = 0

try:
    while True:
        img.clear()
        img.draw_rectangle(0, 0, LCD_W, LCD_H, color=(10,10,10), fill=True)
        img.draw_string_advanced(18, 12, 26, "LCD TOUCH OK", color=(0,255,0))
        img.draw_string_advanced(18, 48, 18, "JD9852 320x240", color=(255,255,0))
        img.draw_string_advanced(18, 76, 16, "touch screen to test", color=(200,200,200))
        img.draw_rectangle(20, 118, 280, 60, color=(0,80,180), fill=True)
        img.draw_string_advanced(40, 138, 22, "TEST BUTTON", color=(255,255,255))
        img.draw_string_advanced(18, 208, 14, "cnt:%d" % count, color=(180,180,180))

        p = tp.read(1)
        if p != () and p is not None:
            pt = p[0]
            if pt.event != 0:
                x = int(pt.x)
                y = int(LCD_H - pt.y)
                img.draw_cross(x, y, color=(255,0,0), size=12, thickness=3)
                img.draw_string_advanced(18, 92, 16, "x=%d y=%d %s" % (x, y, Touch_event.get(pt.event, '?')), color=(0,255,255))
                print("[touch] x=%d y=%d event=%d" % (x, y, pt.event))
        Display.show_image(img)
        count += 1
        time.sleep_ms(40)
except KeyboardInterrupt:
    pass
finally:
    Display.deinit()
    MediaManager.deinit()
