"""
OpenMV 矩形检测与跟踪模块
======================================================================
封装黑框/矩形检测、角点排序、平滑滤波、角点内缩、绘制等完整功能。
从 2023 电赛 E 题任务3A.py 提取并泛化。

原始算法: detect_rectangle 先尝试 img.find_rects()，
          若失败则回退到黑色 blob 角点检测。
          角点经排序 -> 时序平滑 -> 丢失保持 的多级滤波。

用法:
    from xhal_vision_rect import RectDetector, draw_frame
"""

import math


class RectDetector:
    """
    矩形检测器 -- 带时序平滑、稳定确认、丢失保持。
    
    用法:
        detector = RectDetector(alpha=0.1, stable=5, lost_hold=5, clamp=2)
        corners, center = detector.detect(img, roi)
        if corners:
            draw_frame(img, corners)
    """
    
    def __init__(self, alpha=0.1, stable=5, lost_hold=5, clamp_px=2):
        """
        参数:
            alpha:     低通滤波系数 (0~1), 越大越跟手
            stable:    稳定确认所需帧数
            lost_hold: 丢失后沿用帧数
            clamp_px:  每帧最大角点抖动 (像素)
        """
        self._smooth     = None
        self._prev       = None
        self._hits       = 0
        self._lost       = 0
        self._frame      = 0
        self.alpha       = alpha
        self.stable      = stable
        self.lost_hold   = lost_hold
        self.clamp_px    = clamp_px
    
    def reset(self):
        """重置检测器状态 (换场景时调用)"""
        self._smooth = None
        self._prev   = None
        self._hits   = 0
        self._lost   = 0
        self._frame  = 0
    
    @staticmethod
    def _sort_corners(corners):
        """
        将 4 个角点按左上->右上->右下->左下 顺时针排序。
        
        参数:
            corners: [(x1,y1), (x2,y2), (x3,y3), (x4,y4)]
        返回:
            排序后的角点列表
        """
        cx = sum(p[0] for p in corners) / 4
        cy = sum(p[1] for p in corners) / 4
        return sorted(corners,
                      key=lambda p: math.atan2(p[0] - cx, -(p[1] - cy)))
    
    @staticmethod
    def _inset_corners(corners, inset):
        """
        将 4 个角点向内收缩 inset 像素 (沿角点->中心方向)。
        
        参数:
            corners: 排序后的角点列表
            inset:   内缩像素数
        返回:
            内缩后的角点列表
        """
        cx = sum(p[0] for p in corners) / 4
        cy = sum(p[1] for p in corners) / 4
        result = []
        for px, py in corners:
            dx, dy = px - cx, py - cy
            dist = math.sqrt(dx*dx + dy*dy)
            if dist > 0 and dist > inset:
                ratio = (dist - inset) / dist
                result.append((int(cx + dx * ratio),
                               int(cy + dy * ratio)))
            else:
                result.append((px, py))
        return result
    
    def _smooth_rect(self, raw):
        """时序平滑 + 限幅"""
        if self._smooth is None:
            return raw
        result = []
        for i in range(4):
            sx = int(self.alpha * raw[i][0]
                     + (1 - self.alpha) * self._smooth[i][0])
            sy = int(self.alpha * raw[i][1]
                     + (1 - self.alpha) * self._smooth[i][1])
            dx, dy = sx - self._smooth[i][0], sy - self._smooth[i][1]
            if abs(dx) > self.clamp_px:
                sx = self._smooth[i][0] + (
                    self.clamp_px if dx > 0 else -self.clamp_px)
            if abs(dy) > self.clamp_px:
                sy = self._smooth[i][1] + (
                    self.clamp_px if dy > 0 else -self.clamp_px)
            result.append((sx, sy))
        return result
    
    def _detect_raw(self, img, roi, black_threshold, use_blob_fallback):
        """
        原始角点检测: 优先 img.find_rects()，
        失败时回退到黑色 blob 角点。
        """
        rects = img.find_rects(roi=roi, threshold=5000)
        if rects:
            best = max(rects, key=lambda r: r.magnitude())
            w, h = best.w(), best.h()
            area = w * h
            cam_w = roi[2] if roi else img.width()
            cam_h = roi[3] if roi else img.height()
            if 200 < area < cam_w * cam_h * 0.9:
                if w > 0 and h > 0 and 0.3 < (
                        w / h if w > h else h / w) < 5.0:
                    c = best.corners()
                    if c and len(c) == 4:
                        return self._sort_corners(c)
        
        if use_blob_fallback:
            blobs = img.find_blobs([black_threshold],
                                   roi=roi,
                                   pixels_threshold=15,
                                   area_threshold=50, merge=True)
            if blobs:
                blobs.sort(key=lambda b: b.area(), reverse=True)
                c = blobs[0].corners()
                if c and len(c) == 4:
                    return self._sort_corners(c)
        return None
    
    def detect(self, img, roi=None,
               black_threshold=(13, 37, -39, 20, -13, 13),
               use_blob_fallback=True):
        """
        检测矩形，返回时序稳定的角点与中心坐标。
        
        参数:
            img:               图像
            roi:               检测区域 (x,y,w,h), None=全图
            black_threshold:   黑色 LAB 阈值 (blob 回退用)
            use_blob_fallback: 是否启用黑色 blob 回退
        返回:
            (corners, center):
                corners: 4 角点 [(x1,y1), ...] 或 None
                center:  (cx, cy) 或 None
        """
        self._frame += 1
        raw_corners = self._detect_raw(img, roi, black_threshold,
                                       use_blob_fallback)
        
        if raw_corners:
            self._hits += 1
            self._lost = 0
            if self._hits >= self.stable:
                self._smooth = self._smooth_rect(raw_corners)
                self._prev = [p[:] for p in self._smooth]
            corners = (self._smooth if self._hits >= self.stable
                       else self._prev)
            if corners:
                cx = sum(p[0] for p in corners) / 4
                cy = sum(p[1] for p in corners) / 4
                return (corners, (cx, cy))
            return (None, None)
        else:
            self._lost += 1
            self._hits = 0
            if self._lost <= self.lost_hold and self._prev:
                cx = sum(p[0] for p in self._prev) / 4
                cy = sum(p[1] for p in self._prev) / 4
                return (self._prev, (cx, cy))
            self._smooth = None
            return (None, None)


# ==================== 绘制函数 ====================

RECT_LABELS = ["TL", "TR", "BR", "BL"]

def draw_frame(img, corners, color=(255, 255, 0),
               circle_color=(255, 0, 255), thickness=1,
               labels=RECT_LABELS):
    """
    绘制矩形框 + 角点标记 + 标签。
    """
    for i in range(4):
        p1 = corners[i]
        p2 = corners[(i + 1) % 4]
        img.draw_line(p1[0], p1[1], p2[0], p2[1],
                      color=color, thickness=thickness)
        img.draw_circle(p1[0], p1[1], 6,
                        color=circle_color, thickness=2)
        if labels:
            img.draw_string(p1[0] - 8, p1[1] - 18,
                            labels[i], color=circle_color)
