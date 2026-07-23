"""
K230 步进电机云台 PID 闭环控制
======================================================================
从 2025 电赛 E 题 k230_main_v3.py 提取并封装。

提供云台 PID 位置闭环、脉冲累计追踪、位置保存/恢复功能。
底层依赖 xhal_emm42.py 的 Emm42 类控制张大头步进电机。

用法:
    from xhal_k230_gimbal import GimbalCtrl

    gimbal = GimbalCtrl(uart, pan_addr=1, tilt_addr=2)
    gimbal.enable()
    gimbal.move_gimbal(dx, dy, pid_cfg)
    gimbal.save_position()
"""

import json
import math
import time


# ==================== 默认PID参数 ====================

# 模式一、二：稳追踪
M1_PID = {'P': 8, 'I': 0, 'D': 3.5, 'MAX': 300, 'ALPHA': 0.5, 'DEAD': 4.2}
M2_PID = {'P': 8, 'I': 0, 'D': 3.5, 'MAX': 300, 'ALPHA': 0.5, 'DEAD': 4.2}
# 模式三：快速追踪（激进）
M3_PID = {'P': 12, 'I': 0, 'D': 2, 'MAX': 500, 'ALPHA': 0.6, 'DEAD': 3}

# ==================== 电机默认参数 ====================

DEFAULT_MOTOR_RPM = 200
DEFAULT_MOTOR_ACC = 5
DEFAULT_MIN_PULSES = 60
DEFAULT_POS_FILE = "/sdcard/motor_pos.json"


# ==================== 云台控制器 ====================

class GimbalCtrl:
    """
    步进电机云台 PID 位置闭环控制器。

    管理两个轴的 PID 状态、脉冲累计、位置保存/读取。

    用法:
        gimbal = GimbalCtrl(uart)
        gimbal.enable()

        # 追踪循环
        while True:
            dx = FRAME_CX - target_x
            dy = FRAME_CY - target_y
            gimbal.move_gimbal(dx, dy, M1_PID)
    """

    def __init__(self, uart, pan_addr=1, tilt_addr=2,
                 rpm=DEFAULT_MOTOR_RPM, acc=DEFAULT_MOTOR_ACC,
                 min_pulses=DEFAULT_MIN_PULSES,
                 pos_file=DEFAULT_POS_FILE):
        """
        初始化云台控制器。

        参数:
            uart:       machine.UART 实例（已初始化 115200 8N1）
            pan_addr:   水平电机地址（默认 1）
            tilt_addr:  垂直电机地址（默认 2）
            rpm:        电机转速（默认 200 RPM）
            acc:        加速度（默认 5）
            min_pulses: 最小脉冲数，低于此值不动作（默认 60）
            pos_file:   位置保存文件路径
        """
        from xhal_emm42 import Emm42, CW, CCW

        self.pan_motor = Emm42(uart, addr=pan_addr)
        self.tilt_motor = Emm42(uart, addr=tilt_addr)
        self.CW = CW
        self.CCW = CCW
        self.rpm = rpm
        self.acc = acc
        self.min_pulses = min_pulses
        self.pos_file = pos_file

        # 累计脉冲（用于位置恢复）
        self.pan_total = 0
        self.tilt_total = 0

        # PID 内部状态（惰性初始化）
        self._ix = 0.0
        self._iy = 0.0
        self._lx = 0.0
        self._ly = 0.0

    # ==================== 基础操作 ====================

    def enable(self):
        """使能两个电机。"""
        self.pan_motor.enable(True)
        time.sleep_ms(30)
        self.tilt_motor.enable(True)
        time.sleep_ms(30)

    def disable(self):
        """失能两个电机。"""
        self.pan_motor.enable(False)
        time.sleep_ms(10)
        self.tilt_motor.enable(False)
        time.sleep_ms(10)

    def reset_pulse(self):
        """清零累计脉冲（换模式时调用）。"""
        self.pan_total = 0
        self.tilt_total = 0

    def reset_pid(self):
        """重置 PID 内部状态。"""
        self._ix = 0.0
        self._iy = 0.0
        self._lx = 0.0
        self._ly = 0.0

    # ==================== 脉冲累计命令 ====================

    def _mc(self, addr, direction, pulses):
        """
        发送电机命令并累计脉冲。

        参数:
            addr:      电机地址（1=pan, 2=tilt）
            direction: 方向（0=CW, 1=CCW）
            pulses:    脉冲数
        """
        if addr == 1:
            self.pan_total += -pulses if direction else pulses
            self.pan_motor.move_rel(direction, self.rpm, self.acc, pulses)
        else:
            self.tilt_total += -pulses if direction else pulses
            self.tilt_motor.move_rel(direction, self.rpm, self.acc, pulses)

    # ==================== PID 位置闭环 ====================

    def move_gimbal(self, dx_px, dy_px, pid):
        """
        PID 位置闭环 — 将偏移量转换为电机脉冲。

        包含低通滤波、死区、积分限幅、微分先行。

        参数:
            dx_px: 水平方向像素偏移（目标 - 画面中心）
            dy_px: 垂直方向像素偏移（目标 - 画面中心）
            pid:   PID 参数字典:
                       P, I, D    — PID 系数
                       MAX        — 最大输出脉冲
                       ALPHA      — 低通滤波系数 (0~1)
                       DEAD       — 死区 (像素)
        """
        # 低通滤波
        sx = self._lx * (1 - pid['ALPHA']) + dx_px * pid['ALPHA']
        sy = self._ly * (1 - pid['ALPHA']) + dy_px * pid['ALPHA']

        # 死区判断
        if (-pid['DEAD'] < sx < pid['DEAD'] and
            -pid['DEAD'] < sy < pid['DEAD']):
            self._lx = sx
            self._ly = sy
            return

        # 积分项
        self._ix += sx * pid['I']
        self._iy += sy * pid['I']
        self._ix = max(-500, min(500, self._ix))
        self._iy = max(-500, min(500, self._iy))

        # 微分项
        dvx = sx - self._lx
        dvy = sy - self._ly

        # 合成输出
        pp = int(sx * pid['P'] + self._ix + dvx * pid['D'])
        tp = int(sy * pid['P'] + self._iy + dvy * pid['D'])
        self._lx = sx
        self._ly = sy

        # 限幅
        pp = max(-pid['MAX'], min(pid['MAX'], pp))
        tp = max(-pid['MAX'], min(pid['MAX'], tp))

        # 最小脉冲检查
        if abs(pp) < self.min_pulses and abs(tp) < self.min_pulses:
            return

        # 发送命令
        self._mc(1, 0 if pp > 0 else 1, abs(pp))
        if abs(pp) >= self.min_pulses:
            time.sleep_ms(1)
        self._mc(2, 0 if tp < 0 else 1, abs(tp))

    # ==================== 位置保存 / 读取 ====================

    def save_position(self):
        """将当前累计脉冲保存到文件。"""
        try:
            with open(self.pos_file, 'w') as f:
                json.dump({
                    'pan': self.pan_total,
                    'tilt': self.tilt_total
                }, f)
            print("POS saved: pan=%d tilt=%d" % (self.pan_total,
                                                  self.tilt_total))
        except Exception as e:
            print("POS save failed: %s" % e)

    def load_position(self):
        """
        从文件读取累计脉冲。

        返回:
            (pan, tilt) 元组
        """
        try:
            with open(self.pos_file, 'r') as f:
                d = json.load(f)
            print("POS loaded: pan=%d tilt=%d" % (d['pan'], d['tilt']))
            return d['pan'], d['tilt']
        except Exception as e:
            print("POS not found (%s), use 0" % e)
            return 0, 0

    def move_to_position(self, target_pan, target_tilt):
        """
        从当前位置走到目标脉冲位置。

        参数:
            target_pan:   目标水平脉冲
            target_tilt:  目标垂直脉冲
        """
        dp = target_pan - self.pan_total
        dt = target_tilt - self.tilt_total
        print("move: dp=%+d(%d) dt=%+d(%d)" % (dp, abs(dp), dt, abs(dt)))

        if dp != 0:
            self._mc(1, 0 if dp > 0 else 1, abs(dp))
            time.sleep_ms(100)
        if dt != 0:
            self._mc(2, 0 if dt > 0 else 1, abs(dt))
            time.sleep_ms(500)
