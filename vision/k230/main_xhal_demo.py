"""
2025 电赛 E 题 — 视觉控制步进电机云台（使用 XHAL 库）
======================================================================
演示如何使用 XHAL-storage/vision/k230 库函数重写 k230_main_v3.py。

相比原始代码，主要区别:
  - 功能拆分为 5 个可复用模块，遵循 XHAL 分层和命名规范
  - 电机控制通过 xhal_emm42.Emm42 底层驱动，上层用 GimbalCtrl 封装
  - 矩形检测用 RectDetectorK230，支持参数化配置
  - 激光校准用 LaserCalibrator，支持两点法和单点法切换
  - LCD/触摸/相机用 xhal_k230_lcd 统一管理

硬件配置:
  - K230 + JD9852 LCD (320x240)
  - Sensor OV5647 (640x480)
  - 张大头 Emm42 步进电机 x2 (pan addr=1, tilt addr=2)
  - UART3 (TX=32, RX=33) @ 115200 8N1
"""

import time
from machine import UART, FPIOA

# ==================== XHAL 库导入 ====================

from xhal_k230_lcd import (
    camera_init, camera_deinit,
    read_touch, lcd_show, draw_menu,
    check_exit_touch, snapshot,
    FRAME_CX, FRAME_CY, LCD_W, LCD_H
)
from xhal_k230_rect import RectDetectorK230, draw_rect_target, draw_lost_target
from xhal_k230_gimbal import GimbalCtrl, M1_PID, M2_PID
from xhal_k230_calib import LaserCalibrator


# ==================== UART 初始化 ====================

def uart_init():
    fpioa = FPIOA()
    fpioa.set_function(32, fpioa.UART3_TXD)
    fpioa.set_function(33, fpioa.UART3_RXD)
    uart = UART(UART.UART3, baudrate=115200,
                bits=UART.EIGHTBITS, parity=UART.PARITY_NONE,
                stop=UART.STOPBITS_ONE)
    return uart


# ==================== 全局实例 ====================

# 主循环中创建的实例:
#   detector = RectDetectorK230()
#   gimbal   = GimbalCtrl(uart)
#   calib    = LaserCalibrator()


# ==================== 模式 1: 标定 + 追踪 ====================

def mode1(detector, gimbal, calib):
    """
    模式一（赛题二）：自由放置 → 标定 → 追踪 → 记位置。

    参数:
        detector: RectDetectorK230 实例
        gimbal:   GimbalCtrl 实例
        calib:    LaserCalibrator 实例
    """
    print("\n====== MODE 1: CALIB + TRACK ======")
    gimbal.reset_pulse()
    gimbal.reset_pid()
    gimbal.enable()

    fps = time.clock()
    calib_timer = time.ticks_ms()
    calib_phase = 0
    calib_frames = 0
    calib_ref_area = 0
    mode_str = "MODE1"
    last_center = (FRAME_CX, FRAME_CY)
    last_area = 0
    last_corners = None

    try:
        while True:
            fps.tick()
            img = snapshot()
            if img is None:
                continue
            img_np = img.to_numpy_ref()

            # 矩形检测
            result = detector.detect(img_np)
            best_center = None
            if result:
                best_center, best_corners, best_area = result
                last_center = best_center
                last_area = best_area
                last_corners = best_corners

                now = time.ticks_ms()
                sec = (now - calib_timer) // 1000

                # 标定阶段
                if sec < 1:
                    calib_phase = 0
                    img.draw_string_advanced(10, 70, 30,
                        "CALIB [%d/3]" % (sec + 1), color=(255, 255, 0))
                elif sec < 2:
                    if calib_phase == 0:
                        calib_phase = 1
                        calib_frames = 0
                        calib_ref_area = 0
                        print("=== CALIB PHASE 1 ===")
                    calib_frames += 1
                    calib_ref_area += last_area
                elif sec < 3:
                    if calib_phase == 1:
                        calib_phase = 2
                        if calib_frames > 0:
                            calib_ref_area //= calib_frames
                        calib_frames = 0
                        print("=== CALIB PHASE 2 ===")
                    calib_frames += 1
                else:
                    if calib_phase == 2:
                        calib_phase = 3
                        calib.set_ref_area(calib_ref_area)
                        print("=== TRACKING ===")
                        print("RefArea=%d" % calib_ref_area)

                    # 偏移计算
                    ox, oy = calib.calc_offset(last_area)
                    cx = last_center[0] - ox
                    cy = last_center[1] - oy
                    dx = FRAME_CX - cx
                    dy = FRAME_CY - cy
                    gimbal.move_gimbal(dx, dy, M1_PID)
                    print("TRK: t(%d,%d) a=%d dx=%+d dy=%+d off(%d,%d)" % (
                        last_center[0], last_center[1], last_area,
                        dx, dy, ox, oy))

                # 画图
                draw_rect_target(img, last_corners, last_center)
                img.draw_string_advanced(10, 10, 30,
                    "MODE1 %dfps" % int(fps.fps()), color=(0, 255, 0))

            else:
                if last_corners is not None:
                    draw_lost_target(img, last_corners)
                    img.draw_string_advanced(10, 10, 30,
                        "Hold", color=(100, 100, 100))
                else:
                    img.draw_string_advanced(10, 10, 30,
                        "No target", color=(255, 0, 0))

            # LCD 显示
            lcd_show(mode_str, int(fps.fps()),
                     "t(%d,%d)" % (last_center[0], last_center[1]))

            # 触摸退出
            t = read_touch()
            if check_exit_touch(t):
                gimbal.save_position()
                print("MODE1 exit")
                return

    except Exception as e:
        print("MODE1 err: %s" % e)
        gimbal.save_position()


# ==================== 模式 2: D-Pad 规划 + 执行 ====================

def mode2(detector, gimbal, calib):
    """
    模式二（赛题三）：手动 D-Pad 规划云台角度 → 执行 → 自动锁定。

    参数:
        detector: RectDetectorK230 实例
        gimbal:   GimbalCtrl 实例
        calib:    LaserCalibrator 实例
    """
    import math

    print("\n====== MODE 2: PLAN + EXECUTE ======")
    gimbal.reset_pulse()
    gimbal.enable()

    STEP30 = 4300  # 30 度 ≈ 4300 脉冲
    acc_pan = 0
    acc_tilt = 0

    fps = time.clock()
    best_center = None
    manual_mode = True

    dpad_buf = image.Image(LCD_W, LCD_H, image.RGB565)

    def draw_dpad():
        dpad_buf.clear()
        dpad_buf.draw_rectangle(0, 0, LCD_W, LCD_H,
                                 color=(20, 20, 20), fill=True)

        # 方向按钮
        dpad_buf.draw_circle(160, 55, 28, color=(0, 120, 0), fill=True)
        dpad_buf.draw_string_advanced(152, 47, 16, "^",
                                       color=(255, 255, 255))
        dpad_buf.draw_circle(160, 185, 28, color=(0, 120, 0), fill=True)
        dpad_buf.draw_string_advanced(152, 177, 16, "v",
                                       color=(255, 255, 255))
        dpad_buf.draw_circle(55, 120, 28, color=(0, 120, 0), fill=True)
        dpad_buf.draw_string_advanced(47, 112, 16, "<",
                                       color=(255, 255, 255))
        dpad_buf.draw_circle(265, 120, 28, color=(0, 120, 0), fill=True)
        dpad_buf.draw_string_advanced(257, 112, 16, ">",
                                       color=(255, 255, 255))

        # GO 按钮
        dpad_buf.draw_circle(160, 120, 24, color=(200, 0, 0), fill=True)
        dpad_buf.draw_string_advanced(146, 112, 24, "GO",
                                       color=(255, 255, 255))

        # 累计信息
        lp = -acc_pan // STEP30
        rp = acc_pan // STEP30
        up = -acc_tilt // STEP30
        dp = acc_tilt // STEP30
        status = "Plan: %dR %dL %dU %dD" % (rp, lp, up, dp)
        dpad_buf.draw_string_advanced(20, 8, 16, status,
                                       color=(200, 200, 100))

        # 目标检测提示
        if best_center is not None:
            dpad_buf.draw_string_advanced(20, 28, 16,
                "TARGET VISIBLE!", color=(0, 255, 0))
            dpad_buf.draw_cross(
                int(best_center[0] * LCD_W / 640),
                int(best_center[1] * LCD_H / 480),
                color=(0, 255, 0), size=10, thickness=2)
        else:
            dpad_buf.draw_string_advanced(20, 28, 16,
                "No target", color=(100, 100, 100))

    try:
        while True:
            fps.tick()
            img = snapshot()
            if img is None:
                continue
            img_np = img.to_numpy_ref()

            result = detector.detect(img_np)
            best_center = None
            if result:
                best_center, best_corners, best_area = result

            # 触摸处理
            t = read_touch()
            if t and t[2] == 1:
                x, y = t[0], t[1]
                if check_exit_touch(t):
                    print("MODE2 exit")
                    return

                if manual_mode:
                    # 上
                    if 130 < x < 190 and 25 < y < 85:
                        acc_tilt -= STEP30
                        print("Plan UP +30deg (total %d)" %
                              (-acc_tilt // STEP30))
                    # 下
                    elif 130 < x < 190 and 155 < y < 215:
                        acc_tilt += STEP30
                        print("Plan DOWN +30deg (total %d)" %
                              (acc_tilt // STEP30))
                    # 左
                    elif 25 < x < 85 and 90 < y < 150:
                        acc_pan -= STEP30
                        print("Plan LEFT +30deg (total %d)" %
                              (-acc_pan // STEP30))
                    # 右
                    elif 235 < x < 295 and 90 < y < 150:
                        acc_pan += STEP30
                        print("Plan RIGHT +30deg (total %d)" %
                              (acc_pan // STEP30))
                    # GO → 执行并进入模式1追踪
                    elif 135 < x < 185 and 95 < y < 145:
                        print("EXECUTE: pan=%+d tilt=%+d" %
                              (acc_pan, acc_tilt))
                        if acc_pan:
                            gimbal._mc(1, 0 if acc_pan > 0 else 1,
                                       abs(acc_pan))
                            time.sleep_ms(200)
                        if acc_tilt:
                            gimbal._mc(2, 0 if acc_tilt > 0 else 1,
                                       abs(acc_tilt))
                            time.sleep_ms(200)
                        print("Executed, entering MODE1 tracking...")
                        mode1(detector, gimbal, calib)
                        return

            if manual_mode:
                draw_dpad()
                from media.display import Display
                Display.show_image(dpad_buf)

    except Exception as e:
        print("MODE2 err: %s" % e)


# ==================== 模式 3: 快速追踪 ====================

def mode3(detector, gimbal, calib):
    """
    模式三（发挥部分）：快速追踪，使用激进 PID 参数。

    参数:
        detector: RectDetectorK230 实例
        gimbal:   GimbalCtrl 实例
        calib:    LaserCalibrator 实例
    """
    from xhal_k230_gimbal import M3_PID
    global M1_PID
    orig = M1_PID
    import xhal_k230_gimbal as gmod
    gmod.M1_PID = M3_PID
    print("\n====== MODE 3: FAST TRACK ======")
    mode1(detector, gimbal, calib)
    gmod.M1_PID = orig


# ==================== 主程序 ====================

def main():
    """主入口：初始化 → 菜单 → 模式选择。"""
    print("\n=== Target Tracker V3.0 (XHAL) ===")
    camera_init()

    uart = uart_init()
    detector = RectDetectorK230()
    gimbal = GimbalCtrl(uart)
    calib = LaserCalibrator()

    gimbal.enable()

    ui = image.Image(LCD_W, LCD_H, image.RGB565)
    in_menu = True

    try:
        while True:
            if in_menu:
                draw_menu(ui)
                t = read_touch()
                if t and t[2] == 1:
                    x, y = t[0], t[1]
                    if 80 < y < 120:
                        in_menu = False
                        print("=== MODE1 selected ===")
                        mode1(detector, gimbal, calib)
                        in_menu = True
                    elif 130 < y < 170:
                        in_menu = False
                        print("=== MODE2 selected ===")
                        mode2(detector, gimbal, calib)
                        in_menu = True
                    elif 180 < y < 220:
                        in_menu = False
                        print("=== MODE3 selected ===")
                        mode3(detector, gimbal, calib)
                        in_menu = True
                    elif y > 225 and x > 175:
                        print("Releasing motors...")
                        gimbal.disable()
                        print("电机已释放")
            else:
                time.sleep_ms(10)

    except KeyboardInterrupt:
        print("user stop")
    except Exception as e:
        print("Main err: %s" % e)
    finally:
        camera_deinit()


if __name__ == "__main__":
    main()
