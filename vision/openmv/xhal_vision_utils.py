"""
OpenMV 通用工具函数 — 数学工具、协议生成等
======================================================================
从 2023 电赛 E 题视觉代码中提取并封装。
原始文件: 任务一.py, 任务2AAA.py, 任务3A.py, 扩展任务1.py, 追踪近A.py

用法:
    from xhal_vision_utils import clamp, make_cmd, send_angle, pixel_to_angle
"""

# ==================== 数值工具 ====================

def clamp(a, mn, mx):
    """
    将数值 a 限制在 [mn, mx] 范围内。
    
    参数:
        a:  待限制值
        mn: 下限
        mx: 上限
    返回:
        限制后的值
    
    示例:
        clamp(15, 0, 10)  -> 10
        clamp(-5, 0, 10)  -> 0
        clamp(5, 0, 10)   -> 5
    """
    if a < mn:
        return mn
    if a > mx:
        return mx
    return a


# ==================== 舵机角度命令协议 ====================

def make_cmd(pan, tilt):
    """
    生成舵机角度命令字符串。
    格式: "A{tilt:.1f}T{pan:.1f}"
    
    参数:
        pan:  底座角度 (0~180)
        tilt: 俯仰角度 (0~180)
    返回:
        命令字符串, 如 "A90.0T137.5"
    """
    pan  = clamp(pan, 0, 180)
    tilt = clamp(tilt, 0, 180)
    return f"A{tilt:.1f}T{pan:.1f}"


def send_angle(uart, pan, tilt):
    """
    通过 UART 发送舵机角度命令。
    自动补换行符 "\\r\\n"。
    
    参数:
        uart: pyb.UART 对象
        pan:  底座角度
        tilt: 俯仰角度
    返回:
        (pan, tilt) 元组
    
    示例:
        send_angle(uart, 137.5, 90.0)
        # UART 发送: "A90.0T137.5\\r\\n"
    """
    cmd = make_cmd(pan, tilt) + "\r\n"
    uart.write(cmd.encode())
    return (pan, tilt)


# ==================== 像素 -> 角度映射 ====================

def pixel_to_angle(px, py, center_x, center_y,
                   pan_center, tilt_center,
                   pixel_to_deg_pan, pixel_to_deg_tilt,
                   pan_sign, tilt_sign):
    """
    将像素坐标转换为舵机角度 (全局坐标系)。
    
    参数:
        px, py:            目标像素坐标
        center_x, center_y: 画面中心像素坐标
        pan_center, tilt_center: 对准画面中心时的舵机角度
        pixel_to_deg_pan:    水平每像素对应角度
        pixel_to_deg_tilt:   垂直每像素对应角度
        pan_sign, tilt_sign: 方向符号 (+1 或 -1)
    返回:
        (pan, tilt) 角度值, 已限制在 [0, 180]
    
    示例:
        pixel_to_angle(160, 120, 160, 120, 139.3, 88.8, 0.110, 0.145, +1, -1)
        -> (139.3, 88.8)  # 中心点
    """
    dx = px - center_x
    dy = py - center_y
    pan  = pan_center  + dx * pixel_to_deg_pan  * pan_sign
    tilt = tilt_center + dy * pixel_to_deg_tilt * tilt_sign
    return (clamp(pan, 0, 180), clamp(tilt, 0, 180))
