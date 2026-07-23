'''
说明：1.本示例使能看门狗并执行喂狗操作，最后在while循环模拟喂狗操作超时，此时模块重启，断开与IDE的连接
    2.WDT库API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/machine/K230_CanMV_WDT%E6%A8%A1%E5%9D%97API%E6%89%8B%E5%86%8C.html#wdt-api
'''
from machine import WDT
import time

# 实例化wdt，timeout为3s，每隔最多3s必须执行1次喂狗操作
wdt = WDT(1,3)

# 3次喂狗操作
for i in range(3):

    time.sleep(1)
    print(i)

    #喂狗操作
    wdt.feed()

while True:

    time.sleep(0.01)
