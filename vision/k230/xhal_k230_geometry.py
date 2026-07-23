"""
K230 几何工具 — 角点排序、线段交点、点内四边形判断、白色区域检查
======================================================================
从 2025 电赛 E 题 k230_main_v3.py 提取并封装。

适用于 K230 cv_lite 矩形检测后的几何计算与验证。
所有函数为纯算法，不依赖硬件。

用法:
    from xhal_k230_geometry import sort_corners, line_intersection, \
        point_in_quad, check_inside_white
"""

# ==================== 角点排序 ====================

def sort_corners(pts):
    """
    将 4 个无序角点按 左上→右上→右下→左下 顺时针排序。

    参数:
        pts: [(x1,y1), (x2,y2), (x3,y3), (x4,y4)] — 4 个角点

    返回:
        [左上, 右上, 右下, 左下] 顺序排列的角点列表
    """
    s = [p[0] + p[1] for p in pts]
    d = [p[0] - p[1] for p in pts]
    rect = [None] * 4
    rect[0] = pts[s.index(min(s))]
    rect[2] = pts[s.index(max(s))]
    rect[1] = pts[d.index(min(d))]
    rect[3] = pts[d.index(max(d))]
    return rect


# ==================== 线段交点 ====================

def line_intersection(p1, p2, p3, p4):
    """
    计算线段 (p1-p2) 与 (p3-p4) 的交点坐标。

    参数:
        p1, p2: 第一条线段的端点 (x, y)
        p3, p4: 第二条线段的端点 (x, y)

    返回:
        (x, y) 交点坐标（整数），若平行则返回 None
    """
    x1, y1 = p1
    x2, y2 = p2
    x3, y3 = p3
    x4, y4 = p4
    denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
    if denom == 0:
        return None
    t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / denom
    return (int(x1 + t * (x2 - x1)), int(y1 + t * (y2 - y1)))


# ==================== 点内判断 ====================

def point_in_quad(pt, corners):
    """
    判断点是否在四边形内部（射线法 / 奇偶规则）。

    参数:
        pt:     待判断点 (x, y)
        corners: 四边形 4 角点列表 [(x1,y1), (x2,y2), (x3,y3), (x4,y4)]

    返回:
        True  — 点在四边形内部
        False — 点在四边形外部
    """
    x, y = pt
    inside = False
    n = len(corners)
    j = n - 1
    for i in range(n):
        xi, yi = corners[i]
        xj, yj = corners[j]
        if ((yi > y) != (yj > y)) and \
           (x < (xj - xi) * (y - yi) / (yj - yi) + xi):
            inside = not inside
        j = i
    return inside


# ==================== 白色区域检查 ====================

def check_inside_white(img_np, corners, frame_w=640, frame_h=480,
                       bright_threshold=100, white_ratio=0.30):
    """
    检查矩形/四边形内部是否为白色区域（numpy 加速版）。

    在四边形的最小外接矩形中，以 5×5 网格采样，
    统计落在四边形内的采样点中亮度超过阈值的比例。

    参数:
        img_np:          numpy 图像数组，形状 (H, W, 3)，BGR 通道
        corners:         四边形 4 角点 [(x1,y1), ...]
        frame_w:         图像宽度（默认 640）
        frame_h:         图像高度（默认 480）
        bright_threshold: 亮度阈值（各通道 > 此值视为亮，默认 100）
        white_ratio:      白色像素占比阈值（默认 0.30）

    返回:
        (is_white, ratio)
            is_white — bool，是否被认为是白色
            ratio    — float，白色点占采样点的比例
    """
    xs = [c[0] for c in corners]
    ys = [c[1] for c in corners]
    min_x = max(0, min(xs))
    max_x = min(frame_w - 1, max(xs))
    min_y = max(0, min(ys))
    max_y = min(frame_h - 1, max(ys))

    box_w = max_x - min_x + 1
    box_h = max_y - min_y + 1
    if box_w <= 8 or box_h <= 8:
        return False, 0.0

    # 向内缩进 20% 避免边缘干扰
    mx = int(box_w * 0.20)
    my = int(box_h * 0.20)
    rx = min_x + mx
    ry = min_y + my
    rw = box_w - 2 * mx
    rh = box_h - 2 * my
    if rw < 4 or rh < 4:
        return False, 0.0

    bright = 0
    inside_total = 0
    for gy in range(5):
        sy = ry + (rh * gy) // 5
        if sy >= frame_h:
            continue
        for gx in range(5):
            sx = rx + (rw * gx) // 5
            if sx >= frame_w:
                continue
            if not point_in_quad((sx, sy), corners):
                continue
            inside_total += 1
            # numpy (H, W, 3), BGR 通道
            if (int(img_np[sy, sx, 0]) > bright_threshold and
                int(img_np[sy, sx, 1]) > bright_threshold and
                int(img_np[sy, sx, 2]) > bright_threshold):
                bright += 1

    if inside_total == 0:
        return False, 0.0
    ratio = bright / inside_total
    return ratio > white_ratio, ratio * 100
