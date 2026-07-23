"""
XHAL vision — 张大头 Emm42 步进电机串口控制（MicroPython 版）
==================================================================
适用于 K230 / OpenMV / ESP32 等支持 MicroPython 的平台。

接线:
    MCU_TX  → 电机驱动板 R/A/H
    MCU_RX  → 电机驱动板 T/B/L
    GND → GND

校验模式: 默认 0x6B（需与驱动器菜单 Checksum 一致）
"""

from machine import UART
import time

# ================ 校验模式 ================
CHECKSUM_0x6B = 0   # 固定 0x6B
CHECKSUM_XOR = 1    # 异或

CHECKSUM_MODE = CHECKSUM_0x6B

# ================ 方向常量 ================
CW  = 0
CCW = 1


class Emm42:
    """张大头 Emm42 步进电机串口控制类"""

    def __init__(self, uart: UART, addr: int = 0x01):
        """
        参数:
            uart: machine.UART 实例（已初始化）
            addr: 电机地址（默认 0x01）
        """
        self.uart = uart
        self.addr = addr

    def _calc_checksum(self, data: bytes) -> int:
        """计算校验字节"""
        if CHECKSUM_MODE == CHECKSUM_XOR:
            ck = 0
            for b in data:
                ck ^= b
            return ck
        return 0x6B  # 默认

    def _send_cmd(self, func: int, params: bytes = b'') -> int:
        """发送命令帧，返回状态码"""
        payload = bytes([self.addr, func]) + params
        ck = self._calc_checksum(payload)
        frame = payload + bytes([ck])

        self.uart.write(frame)
        time.sleep_ms(10)  # 等待驱动器处理

        # 读响应: [addr][func][status][checksum]
        resp = self.uart.read(4)
        if resp and len(resp) >= 3:
            return resp[2]  # 状态码
        return 0xFF  # 超时

    # ==================== 控制接口 ====================

    def enable(self, on: bool) -> int:
        """电机使能/失能"""
        params = bytes([0xAB, 0x01 if on else 0x00, 0x00])
        return self._send_cmd(0xF3, params)

    def set_speed(self, direction: int, rpm: int, acc: int = 5) -> int:
        """速度模式"""
        params = bytes([
            direction,
            (rpm >> 8) & 0xFF, rpm & 0xFF,
            acc & 0xFF,
            0x00  # 同步标志
        ])
        return self._send_cmd(0xF6, params)

    def move_rel(self, direction: int, rpm: int, acc: int,
                 pulses: int) -> int:
        """相对位置模式"""
        params = bytes([
            direction,
            (rpm >> 8) & 0xFF, rpm & 0xFF,
            acc & 0xFF,
            (pulses >> 24) & 0xFF,
            (pulses >> 16) & 0xFF,
            (pulses >> 8) & 0xFF,
            pulses & 0xFF,
            0x00,  # 相对模式
            0x00   # 同步标志
        ])
        return self._send_cmd(0xFD, params)

    def move_abs(self, direction: int, rpm: int, acc: int,
                 pulses: int) -> int:
        """绝对位置模式"""
        params = bytes([
            direction,
            (rpm >> 8) & 0xFF, rpm & 0xFF,
            acc & 0xFF,
            (pulses >> 24) & 0xFF,
            (pulses >> 16) & 0xFF,
            (pulses >> 8) & 0xFF,
            pulses & 0xFF,
            0x01,  # 绝对模式
            0x00
        ])
        return self._send_cmd(0xFD, params)

    def stop(self) -> int:
        """立即停止"""
        return self._send_cmd(0xFE, bytes([0x98, 0x00]))

    def home(self, mode: int = 0) -> int:
        """
        回零
        mode: 0=单圈就近, 1=单圈方向,
              2=多圈无限位, 3=多圈有限位
        """
        return self._send_cmd(0x9A, bytes([mode, 0x00]))

    def clear_position(self) -> int:
        """当前位置清零"""
        return self._send_cmd(0x0A, bytes([0x6D]))

    # ==================== 读取状态 ====================

    def _read_cmd(self, func: int, data_len: int) -> tuple:
        """发送读取命令，返回 (状态码, 数据字节)"""
        payload = bytes([self.addr, func])
        ck = self._calc_checksum(payload)
        self.uart.write(payload + bytes([ck]))
        time.sleep_ms(10)

        resp = self.uart.read(3 + data_len)
        if resp and len(resp) >= 3 + data_len:
            status = resp[2]
            data = resp[3:3 + data_len]
            return (status, data)
        return (0xFF, b'')

    def read_position(self) -> tuple:
        """
        读取实时位置
        返回: (状态码, 位置值)
        """
        status, data = self._read_cmd(0x36, 5)
        if status == 0x02 and len(data) >= 5:
            val = (data[1] << 24) | (data[2] << 16) | (data[3] << 8) | data[4]
            if data[0]:
                val = -val
            return (status, val)
        return (status, 0)

    def read_speed(self) -> tuple:
        """
        读取实时转速 (RPM)
        返回: (状态码, 转速)
        """
        status, data = self._read_cmd(0x35, 3)
        if status == 0x02 and len(data) >= 3:
            rpm = (data[1] << 8) | data[2]
            if data[0]:
                rpm = -rpm
            return (status, rpm)
        return (status, 0)

    def read_encoder(self) -> tuple:
        """
        读取编码器值 (0~65535)
        返回: (状态码, 编码器值)
        """
        status, data = self._read_cmd(0x31, 2)
        if status == 0x02 and len(data) >= 2:
            val = (data[0] << 8) | data[1]
            return (status, val)
        return (status, 0)

    def read_status_flag(self) -> tuple:
        """
        读取电机状态标志
        返回: (状态码, 标志字节)
              Bit0=使能, Bit1=到位, Bit2=堵转, Bit3=堵转保护
        """
        status, data = self._read_cmd(0x3A, 1)
        if status == 0x02 and len(data) >= 1:
            return (status, data[0])
        return (status, 0)


# ==================== 使用示例 ====================
if __name__ == '__main__':
    # 初始化 UART（根据实际端口调整）
    uart = UART(1, baudrate=115200)
    motor = Emm42(uart, addr=0x01)

    # 使能
    st = motor.enable(True)
    print("使能:", "OK" if st == 0x02 else "FAIL")

    # 速度模式：逆时针 300RPM
    motor.set_speed(CCW, 300, 5)

    time.sleep(2)

    # 位置模式：走 6400 脉冲（2圈 @ 16细分）
    motor.move_rel(CW, 500, 5, 6400)

    time.sleep(1)

    # 读位置
    st, pos = motor.read_position()
    if st == 0x02:
        print("当前位置:", pos)

    motor.stop()
    motor.enable(False)
