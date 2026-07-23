"""
K230 矩形检测 — cv_lite 矩形检测 + 滤波 + 白区判断
======================================================================
从 2025 电赛 E 题 k230_main_v3.py 提取并封装。

适用于 CANNON K230 平台，使用 cv_lite.rgb888_find_rectangles_with_corners。
支持按面积、宽高比、白色内区域做滤波，输出最优矩形。

依赖:
    xhal_k230_geometry.py — sort_corners, line_intersection, check_inside_white

用法:
    from xhal_k230_rect import RectDetectorK230

    detector = RectDetectorK230()
    result = detector.detect(img_np)
    if result:
        center, corners, area = result
        detector.draw(img, corners, center)
"""

import math
from xhal_k230_geometry import sort_corners, line_intersection, \
    check_inside_white


# ==================== 默认检测参数 ====================

DEFAULT_CANNY1 = 50
DEFAULT_CANNY2 = 150
DEFAULT_APPROX_EPS = 0.04
DEFAULT_AREA_MIN_RATIO = 0.001
DEFAULT_MAX_ANGLE_COS = 0.5
DEFAULT_GAUSS_BLUR = 5

DEFAULT_MIN_AREA = 2000
DEFAULT_MAX_ASPECT = 3.0
DEFAULT_FRAME_W = 640
DEFAULT_FRAME_H = 480


# ==================== 矩形检测器 ====================

class RectDetectorK230:
    """
    K230 矩形检测器 — 封装 cv_lite 的矩形检测 + 多维滤波。

    流程:
        1. cv_lite 检测所有矩形角点
        2. 按面积阈值、宽高比过滤
        3. 检查矩形内部是否为白色
        4. 选取面积最大的矩形
        5. 角点排序并计算中心

    用法:
        detector = RectDetectorK230()
        result = detector.detect(img_np)
    """

    def __init__(self,
                 canny1=DEFAULT_CANNY1,
                 canny2=DEFAULT_CANNY2,
                 approx_eps=DEFAULT_APPROX_EPS,
                 area_min_ratio=DEFAULT_AREA_MIN_RATIO,
                 max_angle_cos=DEFAULT_MAX_ANGLE_COS,
                 gauss_blur=DEFAULT_GAUSS_BLUR,
                 min_area=DEFAULT_MIN_AREA,
                 max_aspect=DEFAULT_MAX_ASPECT,
                 frame_w=DEFAULT_FRAME_W,
                 frame_h=DEFAULT_FRAME_H):
        """
        初始化矩形检测器。

        参数:
            canny1:          Canny 低阈值（默认 50）
            canny2:          Canny 高阈值（默认 150）
            approx_eps:      多边形近似精度（默认 0.04）
            area_min_ratio:  最小面积占比（相对于全图，默认 0.001）
            max_angle_cos:   最大角度余弦值（默认 0.5）
            gauss_blur:      高斯模糊核大小（默认 5）
            min_area:        最小像素面积（默认 2000）
            max_aspect:      最大宽高比（默认 3.0）
            frame_w:         图像宽度（默认 640）
            frame_h:         图像高度（默认 480）
        """
        self.canny1 = canny1
        self.canny2 = canny2
        self.approx_eps = approx_eps
        self.area_min_ratio = area_min_ratio
        self.max_angle_cos = max_angle_cos
        self.gauss_blur = gauss_blur
        self.min_area = min_area
        self.max_aspect = max_aspect
        self.frame_w = frame_w
        self.frame_h = frame_h
        self._image_shape = [frame_h, frame_w]

    def detect(self, img_np):
        """
        在图像中检测最佳矩形目标。

        参数:
            img_np: numpy 图像数组，形状 (H, W, 3)，BGR 格式
                    （由 sensor.snapshot().to_numpy_ref() 获得）

        返回:
            (center, corners, area) — 若检测到有效矩形
                center:  (cx, cy) 矩形中心坐标
                corners: 排序后的 4 角点 [(x1,y1), (x2,y2), (x3,y3), (x4,y4)]
                area:    矩形面积
            None — 未检测到有效矩形
        """
        import cv_lite

        rects = cv_lite.rgb888_find_rectangles_with_corners(
            self._image_shape, img_np,
            self.canny1, self.canny2, self.approx_eps,
            self.area_min_ratio, self.max_angle_cos, self.gauss_blur)

        if not rects:
            return None

        best_center = None
        best_area = 0
        best_corners = None

        for r in rects:
            w = int(r[2])
            h = int(r[3])
            area = w * h

            # 面积过滤
            if area < self.min_area:
                continue

            # 宽高比过滤
            if min(w, h) > 0:
                asp = max(w, h) / min(w, h)
            else:
                asp = 999
            if asp < 1.0 or asp > self.max_aspect:
                continue

            # 提取 4 角点
            pts = [
                (int(r[4]), int(r[5])),
                (int(r[6]), int(r[7])),
                (int(r[8]), int(r[9])),
                (int(r[10]), int(r[11]))
            ]

            # 内部白色检查
            valid, _ = check_inside_white(img_np, pts,
                                          self.frame_w, self.frame_h)
            if not valid:
                continue

            # 角点排序 & 求中心
            sc = sort_corners(pts)
            c = line_intersection(sc[0], sc[2], sc[1], sc[3])
            if c is None:
                continue

            if area > best_area:
                best_area = area
                best_center = c
                best_corners = sc

        if best_center is None:
            return None

        return (best_center, best_corners, best_area)


# ==================== 绘制辅助 ====================

def draw_rect_target(img, corners, center, color_box=(0, 255, 0),
                     color_center=(0, 0, 255), color_cross=(128, 128, 128),
                     thickness=2, cross_size=15, center_size=8):
    """
    在图像上绘制矩形框 + 中心十字 + 画面中心参考。

    参数:
        img:           图像对象（sensor.snapshot()）
        corners:       排序后的 4 角点 [(x1,y1), ...]
        center:        矩形中心 (cx, cy)
        color_box:     矩形框颜色（默认绿色）
        color_center:  中心十字颜色（默认蓝色）
        color_cross:   画面中心参考十字颜色（默认灰色）
        thickness:     矩形框线宽
        cross_size:    矩形中心十字半长
        center_size:   画面中心参考十字半长
    """
    # 矩形框
    for i in range(4):
        p1 = corners[i]
        p2 = corners[(i + 1) % 4]
        img.draw_line(p1[0], p1[1], p2[0], p2[1],
                      color=color_box, thickness=thickness)

    # 矩形中心
    img.draw_cross(center[0], center[1],
                   color=color_center, size=cross_size, thickness=thickness)

    # 画面中心参考
    frame_cx = img.width() // 2
    frame_cy = img.height() // 2
    img.draw_cross(frame_cx, frame_cy,
                   color=color_cross, size=center_size, thickness=1)


def draw_lost_target(img, last_corners, color=(100, 100, 100),
                     thickness=1):
    """
    目标丢失时绘制淡化的上一帧矩形框。

    参数:
        img:          图像对象
        last_corners: 上一帧的角点
        color:        淡化颜色（默认灰色）
        thickness:    线宽
    """
    for i in range(4):
        p1 = last_corners[i]
        p2 = last_corners[(i + 1) % 4]
        img.draw_line(p1[0], p1[1], p2[0], p2[1],
                      color=color, thickness=thickness)
