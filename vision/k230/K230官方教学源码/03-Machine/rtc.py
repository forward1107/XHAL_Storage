'''
说明：1.本示例读取芯片RTC时钟模块（支持掉电计时）的系统时间，并重置系统时间为指定时间点
    2.RTC库API参考：
        https://www.kendryte.com/k230_canmv/zh/main/zh/api/machine/K230_CanMV_RTC%E6%A8%A1%E5%9D%97API%E6%89%8B%E5%86%8C.html#rtc-api
'''
from machine import RTC

# 实例化RTC
rtc = RTC()
# 获取当前时间
print(rtc.datetime())
# 设置当前时间
rtc.init((2024,2,28,2,23,59,0,0))
