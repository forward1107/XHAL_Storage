"""
K230 激光偏移校准
======================================================================
从 2025 电赛 E 题 k230_main_v3.py 提取并封装。

提供两种激光偏移补偿方案:
  1. 两点校准法 — 基于面积-偏移拟合的线性插值
  2. 单点比例法 — 基于参考面积的等比缩放

偏移量 = 激光在画面上的位置 - 靶心中心，
目的是让激光落在靶心中心而非矩形中心。

用法:
    from xhal_k230_calib import LaserCalibrator

    calib = LaserCalibrator()
    ox, oy = calib.calc_offset(area)
"""

import math


# ==================== 校准参数 ====================

# 两点校准预计算值（由 print 输出得出，硬编码）
CALIB_AX = -10
CALIB_BX = 0.036
CALIB_AY = 93.0
CALIB_BY = -0.145

# 单点校准法默认值
DEFAULT_LASER_OFFSET_X = -3
DEFAULT_LASER_OFFSET_Y = 33
DEFAULT_OFFSET_SCALE = 1.2


# ==================== 偏移植计算器 ====================

class LaserCalibrator:
    """
    激光偏移补偿计算器。

    支持两种校准策略:
      - two_point: 两点校准法，使用面积-偏移线性拟合
        offset = A + B * sqrt(area)
      - single: 单点比例法，使用参考面积的等比缩放
        offset = base_offset * sqrt(ref_area / area) * scale

    用法:
        calib = LaserCalibrator(method='two_point')
        ox, oy = calib.calc_offset(area)
    """

    def __init__(self, method='two_point',
                 offset_scale=DEFAULT_OFFSET_SCALE,
                 laser_off_x=DEFAULT_LASER_OFFSET_X,
                 laser_off_y=DEFAULT_LASER_OFFSET_Y):
        """
        初始化激光校准器。

        参数:
            method:      校准方法 ('two_point' 或 'single')
            offset_scale: 偏移缩放系数（默认 1.2）
            laser_off_x:  单点法基础水平偏移（默认 -3）
            laser_off_y:  单点法基础垂直偏移（默认 33）
        """
        self.method = method
        self.offset_scale = offset_scale
        self.laser_off_x = laser_off_x
        self.laser_off_y = laser_off_y

        # 两点法预计算系数
        self.ax = CALIB_AX
        self.bx = CALIB_BX
        self.ay = CALIB_AY
        self.by = CALIB_BY

        # 单点法参考面积（标定阶段采集）
        self._ref_area = 0

    def set_ref_area(self, area):
        """
        设置单点法参考面积。

        参数:
            area: 标定阶段采集的目标面积
        """
        self._ref_area = area

    def calc_offset(self, area):
        """
        根据目标面积计算激光偏移补偿量。

        参数:
            area: 当前检测到的目标矩形面积（像素）

        返回:
            (ox, oy) — 水平和垂直偏移量（整数像素）
        """
        if self.method == 'two_point':
            return self._calc_two_point(area)
        return self._calc_single(area)

    def _calc_two_point(self, area):
        """两点校准法: off = A + B * sqrt(area)"""
        sa = math.sqrt(area)
        ox = int((self.ax + self.bx * sa) * self.offset_scale)
        oy = int((self.ay + self.by * sa) * self.offset_scale)
        return (ox, oy)

    def _calc_single(self, area):
        """单点比例法: off = base * sqrt(ref / cur) * scale"""
        sc = 1.0
        if self._ref_area > 0 and area > 100:
            sc = math.sqrt(self._ref_area / area)
            sc = max(0.25, min(4.0, sc))
        ox = int(self.laser_off_x * sc * self.offset_scale)
        oy = int(self.laser_off_y * sc * self.offset_scale)
        return (ox, oy)

    def print_calib(self):
        """打印校准系数（调试用）。"""
        print("calib: AX=%d BX=%.3f  AY=%.1f BY=%.3f" %
              (self.ax, self.bx, self.ay, self.by))
