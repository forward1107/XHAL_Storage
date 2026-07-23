# Vision 视觉层

视觉处理代码目录，按处理器型号分目录管理。

## 目录结构

```
vision/
├── openmv/         OpenMV (MicroPython) 视觉代码
│   ├── __init__.py               XHAL vision 包入口
│   ├── xhal_vision_utils.py      工具函数
│   ├── xhal_vision_camera.py     摄像头初始化
│   ├── xhal_vision_blob.py       Blob 检测与绘制
│   ├── xhal_vision_rect.py       矩形检测（时序平滑）
│   └── xhal_vision_tracker.py    跟踪控制算法
│
└── k230/           嘉楠 K230 — 2025 电赛 E 题 视觉控制云台
    ├── xhal_emm42.py           张大头 Emm42 步进电机驱动
    ├── xhal_k230_geometry.py   几何工具（角点排序/交点/白区检查）
    ├── xhal_k230_rect.py       cv_lite 矩形检测封装
    ├── xhal_k230_gimbal.py     云台 PID 闭环控制
    ├── xhal_k230_calib.py      激光偏移校准
    ├── xhal_k230_lcd.py        LCD 显示 + 触摸 + 相机
    └── main_xhal_demo.py       电赛 E 题主程序示例
```

## openmv 模块说明

所有函数均以 `xhal_vision_` 为前缀，区别于 OpenMV 内置库。

| 模块 | 函数/类 | 说明 |
|:----|:--------|:-----|
| utils | `clamp(a, mn, mx)` | 数值限幅 |
| | `make_cmd(pan, tilt)` | 生成 `A{tilt}T{pan}` 舵机命令 |
| | `send_angle(uart, pan, tilt)` | UART 发送角度命令 |
| | `pixel_to_angle(...)` | 像素坐标转舵机角度 |
| camera | `CameraConfig` | 摄像头配置参数容器 |
| | `camera_init(cfg)` | 初始化摄像头传感器 |
| | `camera_skip(ms)` | 传感器稳定等待 |
| blob | `find_largest_blob(img, threshold)` | 按 LAB 阈值找最大色块 |
| | `draw_blob(img, blob)` | 标记色块位置 |
| | `draw_target_point(img, x, y)` | 标记目标点 |
| rect | `RectDetector` | 矩形检测器（alpha 平滑+丢失保持） |
| | `draw_frame(img, corners)` | 绘制矩形框+角点标签 |
| tracker | `LaserCenteringCtrl` | 激光归中控制器 |
| | `RedToGreenTracker` | 红点跟踪绿点控制器 |
| | `CornerWalker` | 矩形角点遍历控制器 |

## 使用方式

复制整个 vision/openmv/ 目录到 OpenMV 开发板 flash 根目录。
在代码中:

```python
from xhal_vision_camera import camera_init, camera_skip
from xhal_vision_blob import find_largest_blob, draw_blob
from xhal_vision_tracker import LaserCenteringCtrl

camera_init()
camera_skip(2000)

ctrl = LaserCenteringCtrl(step_deg=0.1, arrival_px=2)
while True:
    img = sensor.snapshot()
    blob = find_largest_blob(img, RED_LAB)
    step = ctrl.update(blob)
    # ...
```

## k230 模块说明

所有模块以 `xhal_k230_` 为前缀，专用于 CANNON K230 平台 + cv_lite 视觉库。

| 模块 | 函数/类 | 说明 |
|:----|:--------|:-----|
| emm42 | `Emm42` | Emm42 步进电机串口控制类（使能/速度/位置/回零/读取） |
| geometry | `sort_corners(pts)` | 4 角点顺时针排序 |
| | `line_intersection(p1,p2,p3,p4)` | 线段交点计算 |
| | `point_in_quad(pt, corners)` | 点内四边形判断（射线法） |
| | `check_inside_white(img_np, corners)` | 矩形内部白色区域检测 |
| rect | `RectDetectorK230` | cv_lite 矩形检测器（面积/宽高比/白区滤波） |
| | `draw_rect_target(img, corners, center)` | 绘制矩形框+中心十字 |
| | `draw_lost_target(img, last_corners)` | 目标丢失淡化绘制 |
| gimbal | `GimbalCtrl(uart)` | 云台 PID 位置闭环控制器 |
| | `GimbalCtrl.move_gimbal(dx, dy, pid)` | PID 闭环移动（含滤波/死区/限幅） |
| | `GimbalCtrl.save/load_position()` | 脉冲位置 JSON 持久化 |
| | `GimbalCtrl.move_to_position(pan, tilt)` | 走到目标脉冲位置 |
| calib | `LaserCalibrator(method)` | 激光偏移补偿（两点法/单点比例法） |
| lcd | `camera_init()` | K230 相机 + LCD 初始化 |
| | `camera_deinit()` | 资源释放 |
| | `read_touch()` | 触摸事件读取 |
| | `lcd_show(mode, fps, info)` | LCD 状态 UI（含退出按钮） |
| | `draw_menu(img)` | 三模式主菜单绘制 |

## k230 依赖关系

```
xhal_k230_lcd.py        (无依赖)
xhal_k230_geometry.py   (无依赖)
    ↑
xhal_k230_rect.py       (依赖 geometry)
    |
xhal_k230_calib.py      (无依赖)
    |
xhal_emm42.py           (设备驱动, 依赖 machine.UART)
    ↑
xhal_k230_gimbal.py     (依赖 emm42)

main_xhal_demo.py       (依赖所有 k230 模块)
```

## 使用方式（K230）

复制整个 vision/k230/ 目录到 K230 SD 卡根目录。
在代码中:

```python
from xhal_k230_lcd import camera_init, lcd_show, read_touch
from xhal_k230_rect import RectDetectorK230, draw_rect_target
from xhal_k230_gimbal import GimbalCtrl, M1_PID

camera_init()
gimbal = GimbalCtrl(uart)
detector = RectDetectorK230()

while True:
    img = sensor.snapshot()
    result = detector.detect(img.to_numpy_ref())
    if result:
        center, corners, area = result
        dx = 320 - center[0]
        dy = 240 - center[1]
        gimbal.move_gimbal(dx, dy, M1_PID)
```