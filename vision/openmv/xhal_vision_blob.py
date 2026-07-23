"""
OpenMV Blob 检测与标记模块
======================================================================
封装颜色阈值定义、Blob 查找、光斑绘制等视觉检测功能。
从 2023 电赛 E 题视觉代码中提取并泛化。

用法:
    from xhal_vision_blob import find_largest_blob, draw_blob, draw_target_point
"""


def find_largest_blob(img, threshold, pixels_threshold=3,
                      area_threshold=5, merge=True):
    """
    在图像中查找指定 LAB 阈值下面积最大的 blob。
    
    参数:
        img:              sensor.snapshot() 图像对象
        threshold:        LAB 阈值元组 (L_min, L_max, A_min, A_max, B_min, B_max)
        pixels_threshold: 最小像素数阈值 (默认 3)
        area_threshold:   最小面积阈值 (默认 5)
        merge:            是否合并重叠 blob (默认 True)
    返回:
        blob 对象 (有 .cx(), .cy(), .area(), .w(), .h(), .corners() 等方法)
        若未找到返回 None
    
    示例:
        red_lab = (25, 100, 63, 13, -5, 29)
        blob = find_largest_blob(img, red_lab)
        if blob:
            print("光斑中心: ({}, {}) 面积: {}".format(blob.cx(), blob.cy(), blob.area()))
    """
    blobs = img.find_blobs([threshold],
                           pixels_threshold=pixels_threshold,
                           area_threshold=area_threshold,
                           merge=merge)
    if not blobs:
        return None
    return max(blobs, key=lambda b: b.area())


def draw_blob(img, blob, color=(0, 255, 0), cross_size=8,
              cross_thickness=2, circle=True, label=None):
    """
    在图像上标记 blob 位置 (绿色十字 + 可选圆圈 + 可选文字标签)。
    
    参数:
        img:             图像对象
        blob:            blob 对象
        color:           RGB 颜色元组 (默认绿色)
        cross_size:      十字线半长 (像素)
        cross_thickness: 十字线线宽
        circle:          是否画外圈 (默认 True)
        label:           可选文字标签
    
    示例:
        draw_blob(img, blob, label="TARGET")
    """
    cx, cy = blob.cx(), blob.cy()
    img.draw_cross(cx, cy, color=color, size=cross_size,
                   thickness=cross_thickness)
    if circle:
        radius = int(blob.w() / 2 + 2)
        img.draw_circle(cx, cy, radius, color=color, thickness=2)
    if label is not None:
        img.draw_string(cx + 12, cy - 8, label, color=color)


def draw_target_point(img, x, y, color=(255, 255, 255),
                      size=6, label=None):
    """
    在图像上标记目标点 (白色/自定义十字)。
    
    参数:
        img:   图像对象
        x, y:  目标像素坐标
        color: RGB 颜色 (默认白色)
        size:  十字半长
        label: 可选文字标签
    
    示例:
        draw_target_point(img, 160, 120, label="CENTER")
    """
    img.draw_cross(x, y, color=color, size=size, thickness=1)
    if label is not None:
        img.draw_string(x + 5, y - 12, label, color=color)
