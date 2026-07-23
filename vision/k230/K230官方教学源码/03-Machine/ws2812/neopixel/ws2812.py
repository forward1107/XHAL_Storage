'''
说明：1.本示例点亮板载RGB灯并切换显示不同颜色
    2.neopixel库API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/machine/K230_CanMV_LED%E6%A8%A1%E5%9D%97API%E6%89%8B%E5%86%8C.html#neopixel-api
    3.由于目前使用 GPIO 生成驱动 WS2812 的时序，在发送数据的时候需要关闭中断，因此如果控制比较多的灯珠时，可能会影响其他模块的工作，请酌情选择灯珠数量
'''

import time
from machine import Pin
import neopixel

# === CONFIGURATION ===
NEOPIXEL_PIN = 16     # Change to your actual GPIO pin
NUM_PIXELS   = 1      # Number of WS2812 LEDs

# === INITIALIZE NEOPIXEL OBJECT ===
np = neopixel.NeoPixel(Pin(NEOPIXEL_PIN), NUM_PIXELS)

'''
brief:颜色测试，控制RGB灯显示不同颜色
'''
# === FUNCTION: Show solid colors ===
def test_colors():
    print("[TEST] Setting colors...")

    # 测试色枚举：1.红 2.绿 3.蓝 4.黄
    colors = [(255, 0, 0), (0, 255, 0), (0, 0, 255), (128, 128, 0)]

    # 从测试色枚举出一种测试颜色
    for i, color in enumerate(colors):
        # 将全部RGB灯切换为该种测试色
        for j in range(NUM_PIXELS):
            np[j] = color
        # 将测试色数据发送至RGB
        np.write()
        print(f"  → Color: {color}")
        time.sleep(0.5)

'''
brief:灯珠测试，逐个灯珠显示颜色
'''
# === FUNCTION: Test individual pixel addressing ===
def test_pixels():
    print("[TEST] Lighting up pixels one by one...")

    # 遍历全部灯珠，每次选择一个灯珠显示为青蓝色
    for i in range(NUM_PIXELS):
        np.fill((0, 0, 0))
        np[i] = (0, 255, 128)
        np.write()
        print(f"  → Pixel {i} ON")
        time.sleep(0.2)

'''
brief:清空全部灯珠颜色数据
'''
# === FUNCTION: Clear all pixels ===
def clear():
    np.fill((0, 0, 0))
    np.write()
    print("[TEST] Cleared all pixels.")

# === MAIN TEST SEQUENCE ===
def run_test():
    test_colors()
    test_pixels()
    clear()
    print("[DONE] NeoPixel test completed.")

run_test()
