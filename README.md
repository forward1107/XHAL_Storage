# XHAL_Storage

XHAL-storage 是一套面向嵌入式控制与视觉的模块化代码库：把平台移植、基础驱动、器件驱动、控制算法和工具层拆开，换 MCU 时尽量只改 `port/`，业务代码可以复用。

代码中使用 `XHAL_` 前缀区分自有模块与平台 HAL。

## 目录结构

| 目录 | 层级 | 内容 |
|---|---|---|
| `port/` | 移植层 | 平台检测、`IoPin_t`、GPIO/UART/TIM 基础封装、`board_pins.h` 引脚配置 |
| `drv/` | 基础驱动 | `delay`、软件 I2C（`soft_i2c`） |
| `dev/` | 器件驱动 | AT24Cxx EEPROM、按键、PCA9685、EMM42 步进电机 |
| `algo/` | 算法层 | 一阶低通/移动平均/死区、PID（位置式/增量式） |
| `utils/` | 工具层 | 轻量 FIFO、CRC（CRC 目前还是占位） |
| `example/` | 示例 | `main_template.c`：GPIO + delay + 按键 + PID + UART 的综合用法 |
| `vision/` | 视觉层 | OpenMV、K230、MaixCAM 与 YOLO 工具脚本；详见 `vision/README.md` |

## 支持平台

`port/xhal_port.h` 中已给出的平台检测分支：

- STM32G4 / STM32F1（基于 HAL）
- MSPM0G3507（基于 TI DriverLib）

增加新平台时，在 `port/xhal_port.h` 中增加 `XHAL_PLATFORM_xxx` 分支，并在 `port/board_pins.h` 填引脚即可；算法层和大多数器件驱动不需要改。

## 快速开始

1. 把本仓库加入工程的 include 路径；
2. 根据板子修改 `port/board_pins.h` 和 `port/xhal_port.h` 中的平台配置；
3. 参考 `example/main_template.c` 初始化 `delay`、按键、PID 等模块；
4. 各外设的初始化由 CubeMX / SysConfig / TI DriverLib 生成，按工程实际情况调用。

示例中的关键调用：

```c
#include "xhal_port.h"
#include "board_pins.h"
#include "drv/delay.h"
#include "dev/key.h"
#include "algo/xhal_pid.h"

delay_init();
Key_Init(s_keys, 2);
XHAL_PID_Init(&s_pid_state);
```

## 视觉层

- `vision/openmv/`：OpenMV 视觉工具、色块/矩形检测与跟踪控制；
- `vision/k230/`：K230 云台/激光控制相关代码及 K230 官方教学源码（作为参考资料保留）；
- `vision/maixcan/`：MaixCAM 图传与浏览器录像示例；
- `vision/Yolo/`：YOLO 数据准备/转换/验证脚本，模型与数据集不随代码仓库提交。

> `vision/k230/K230官方教学源码/` 是厂商/官方示例资料，用于开发参考；其他目录为项目中整理的自有代码。部分视觉示例依赖具体摄像头/固件/硬件，需按对应 README 与脚本注释使用。

## 数据与构建产物

仓库只提交代码与文档。以下内容通过 `.gitignore` 排除，不进入 Git：

- `vision/Yolo/dataset/`、`vision/Yolo/外部/`、`vision/Yolo/runs/`
- `vision/Yolo/models/`（`.kmodel`/`.pt` 权重）
- `vision/Yolo/tools/calibration_data/`、`vision/Yolo/tools/test_yolov8/`
- `vision/k230/备份/`、`vision/maixcan/dist/`、`__pycache__/`、`.idea/`

模型、数据集和训练输出如需公开，建议放在 Releases、Git LFS 或独立仓库，避免主代码仓库过大。

## 说明

- `utils/crc.c` / `utils/crc.h` 目前为空占位，后续实现；
- `doc/` 目录当前为空，欢迎补充各模块的接线图与使用说明；
- 没有添加开源许可证；如需对外开源，请先确认代码/资料的归属与许可要求。
