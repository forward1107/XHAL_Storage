import time
from hw.hardware.board import RGB

rgb_led = RGB()
rgb_led.set_color(0, 0, 255, 100)  # 蓝色，100%亮度
time.sleep(1)
rgb_led.set_color(0, 0, 255, 50)   # 蓝色，50%亮度
time.sleep(1)
rgb_led.set_color(0, 0, 255, 10)   # 蓝色，10%亮度
time.sleep(1)
rgb_led.set_color(0, 0, 255, 0)    # 蓝色，0%亮度
time.sleep(1)
rgb_led.set_color(0, 255, 0, 100)  # 绿色，100%亮度
time.sleep(1)
rgb_led.set_color(0, 255, 0, 50)   # 绿色，50%亮度
time.sleep(1)
rgb_led.set_color(0, 255, 0, 10)   # 绿色，10%亮度
time.sleep(1)
rgb_led.set_color(0, 255, 0, 0)    # 绿色，0%亮度
time.sleep(1)
rgb_led.set_color(255, 0, 0, 100)  # 红色，100%亮度
time.sleep(1)
rgb_led.set_color(255, 0, 0, 50)   # 红色，50%亮度
time.sleep(1)
rgb_led.set_color(255, 0, 0, 10)   # 红色，10%亮度
time.sleep(1)
rgb_led.set_color(255, 0, 0, 0)    # 红色，0%亮度
time.sleep(1)
rgb_led.clear() 
