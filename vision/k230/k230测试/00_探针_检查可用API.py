# 探针脚本 v2 - 检查可用 API（修复初始化问题）
import cv_lite
import sys

print("=== cv_lite 可用函数 ===")
for attr in dir(cv_lite):
    if not attr.startswith('_'):
        print(f"  {attr}")

print("\n=== 初始化摄像头获取 Image 对象 ===")
from media.sensor import *
from media.display import *
from media.media import *
import time

sensor = Sensor()
sensor.reset()
sensor.set_framesize(width=320, height=240)
sensor.set_pixformat(Sensor.RGB888)
Display.init(Display.VIRT, to_ide=True)
MediaManager.init()
sensor.run()
time.sleep_ms(500)  # 等摄像头稳定

img = sensor.snapshot()
print(f"img type: {type(img)}")
print(f"\n=== Image 对象中 draw/find/binary 相关方法 ===")
img_methods = []
for attr in dir(img):
    attr_lower = attr.lower()
    if any(k in attr_lower for k in ['draw', 'find', 'blob', 'binary', 'threshold', 'stat', 'hist']):
        img_methods.append(attr)
        print(f"  {attr}")

if not img_methods:
    print("  (无匹配方法)")

print("\n=== numpy 操作测试 ===")
import numpy as np
arr = img.to_numpy_ref()
print(f"arr type: {type(arr)}")
print(f"arr shape: {arr.shape}")
print(f"arr dtype: {arr.dtype}")

r = arr[::4, ::4, 0]
g = arr[::4, ::4, 1]
b = arr[::4, ::4, 2]
mask = (r > 100) & (g < 100) & (b < 100)
print(f"mask: type={type(mask)}, shape={mask.shape}")

tests = [
    ("mask.sum()", lambda: mask.sum()),
    ("r.mean()", lambda: r.mean()),
    ("np.sum(mask)", lambda: np.sum(mask)),
    ("np.mean(r)", lambda: np.mean(r)),
    ("np.nonzero(mask)", lambda: len(np.nonzero(mask)[0])),
    ("np.where(mask)", lambda: len(np.where(mask)[0])),
    ("np.count_nonzero(mask)", lambda: np.count_nonzero(mask)),
]
for name, fn in tests:
    try:
        result = fn()
        print(f"  {name} = {result}  ✅")
    except Exception as e:
        print(f"  {name}  ❌ {e}")

print("\n=== 探针完成 ===")
Display.deinit()
MediaManager.deinit()
