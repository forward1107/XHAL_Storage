"""
OpenMV 目标跟踪控制算法模块
======================================================================
封装了从 2023 电赛 E 题视觉代码中提取的各类跟踪控制逻辑:
  1. LaserCenteringCtrl   -- 红激光归中控制器
  2. RedToGreenTracker    -- 红点跟踪绿点控制器
  3. CornerWalker         -- 矩形角点遍历控制器

用法:
    tracker = RedToGreenTracker(...)
    while True:
        pan_step, tilt_step = tracker.update(red_blob, green_blob)
        if pan_step != 0 or tilt_step != 0:
            send_angle(uart, cur_pan + pan_step, cur_tilt + tilt_step)
"""


class LaserCenteringCtrl:
    """
    红色激光光斑归中控制器。
    
    以画面中心为靶心，步进逼近。每次 update() 返回角度调整量。
    到达阈值内自动归零。
    """
    
    def __init__(self, step_deg=0.1, arrival_px=2,
                 step_every_n=2, timeout=300,
                 center_x=160, center_y=120,
                 px_to_deg_pan=0.068, px_to_deg_tilt=0.089,
                 pan_sign=-1, tilt_sign=-1):
        self.step_deg        = step_deg
        self.arrival_px      = arrival_px
        self.step_every_n    = step_every_n
        self.timeout         = timeout
        self.center_x        = center_x
        self.center_y        = center_y
        self.px_to_deg_pan   = px_to_deg_pan
        self.px_to_deg_tilt  = px_to_deg_tilt
        self.pan_sign        = pan_sign
        self.tilt_sign       = tilt_sign
        
        self.frame_count     = 0
        self.timeout_count   = 0
        self.arrived         = False
        self.timed_out       = False
    
    def reset(self):
        """重置内部状态"""
        self.frame_count   = 0
        self.timeout_count = 0
        self.arrived       = False
        self.timed_out     = False
    
    def update(self, blob):
        """
        单帧更新。返回 (pan_step, tilt_step) 或 None。
        
        参数:
            blob: find_largest_blob 的结果, 若为 None 表示未检测到
        返回:
            (pan_step, tilt_step): 角度调整量
            None: 超时退出信号
            (0, 0): 已到达或无需动作
        """
        from xhal_vision_utils import clamp
        
        self.frame_count += 1
        
        if blob is not None:
            self.timeout_count = 0
            dx = blob.cx() - self.center_x
            dy = blob.cy() - self.center_y
            
            if abs(dx) < self.arrival_px and abs(dy) < self.arrival_px:
                self.arrived = True
                return (0.0, 0.0)
            
            if self.frame_count % self.step_every_n == 0:
                pan_step  = clamp(dx * self.px_to_deg_pan  * self.pan_sign,
                                  -self.step_deg, self.step_deg)
                tilt_step = clamp(dy * self.px_to_deg_tilt * self.tilt_sign,
                                  -self.step_deg, self.step_deg)
                return (pan_step, tilt_step)
        else:
            self.timeout_count += 1
            if self.timeout_count >= self.timeout:
                self.timed_out = True
                return None
        
        return (0.0, 0.0)


class RedToGreenTracker:
    """
    红激光跟踪绿靶点控制器。
    
    检测红色激光点与绿色目标点，计算两点的像素偏移，
    使红点步进逼近绿点。丢失处理:
      - 绿点丢失: 保持不动
      - 红点丢失: 沿用上一步方向继续走
      - 两者均丢失: 等待
    """
    
    def __init__(self, step_deg=0.1, arrival_px=5, step_every_n=1,
                 px_to_deg_pan=0.110, px_to_deg_tilt=0.146,
                 pan_sign=-1, tilt_sign=-1):
        self.step_deg        = step_deg
        self.arrival_px      = arrival_px
        self.step_every_n    = step_every_n
        self.px_to_deg_pan   = px_to_deg_pan
        self.px_to_deg_tilt  = px_to_deg_tilt
        self.pan_sign        = pan_sign
        self.tilt_sign       = tilt_sign
        
        self.frame_count     = 0
        self.last_pan_step   = 0.0
        self.last_tilt_step  = 0.0
        self.status          = "waiting"
    
    def reset(self):
        self.frame_count    = 0
        self.last_pan_step  = 0.0
        self.last_tilt_step = 0.0
        self.status         = "waiting"
    
    def update(self, red_blob, green_blob):
        """
        单帧更新。
        
        参数:
            red_blob:   红色光斑 blob (或 None)
            green_blob: 绿色靶点 blob (或 None)
        返回:
            (pan_step, tilt_step): 角度调整量
            (0, 0): 无需动作
        """
        from xhal_vision_utils import clamp
        
        self.frame_count += 1
        
        if red_blob and green_blob:
            dx = red_blob.cx() - green_blob.cx()
            dy = red_blob.cy() - green_blob.cy()
            
            if abs(dx) < self.arrival_px and abs(dy) < self.arrival_px:
                self.status = "arrived"
                self.last_pan_step  = 0.0
                self.last_tilt_step = 0.0
                return (0.0, 0.0)
            
            if self.frame_count % self.step_every_n == 0:
                pan_step  = clamp(dx * self.px_to_deg_pan  * self.pan_sign,
                                  -self.step_deg, self.step_deg)
                tilt_step = clamp(dy * self.px_to_deg_tilt * self.tilt_sign,
                                  -self.step_deg, self.step_deg)
                self.last_pan_step  = pan_step
                self.last_tilt_step = tilt_step
                self.status = "tracking"
                return (pan_step, tilt_step)
        
        elif red_blob and not green_blob:
            self.status = "green_lost"
            self.last_pan_step  = 0.0
            self.last_tilt_step = 0.0
            return (0.0, 0.0)
        
        elif not red_blob and green_blob:
            if (self.frame_count % self.step_every_n == 0 and
                    (self.last_pan_step != 0.0 or
                     self.last_tilt_step != 0.0)):
                self.status = "red_lost"
                return (self.last_pan_step, self.last_tilt_step)
        
        else:
            self.status = "both_lost"
            self.last_pan_step  = 0.0
            self.last_tilt_step = 0.0
        
        return (0.0, 0.0)


class CornerWalker:
    """
    矩形角点遍历控制器。
    
    锁定矩形 4 角后，驱动舵机从左上->右上->右下->左下->循环 走圈。
    """
    
    def __init__(self, corner_angles, step_deg=0.48,
                 step_every_n=5, stay_frames=30):
        self.angles      = corner_angles
        self.step_deg    = step_deg
        self.step_every  = step_every_n
        self.stay_frames = stay_frames
        
        self._target_idx   = 0
        self._state        = "moving"
        self._stay_count   = 0
        self._step_idx     = 0
        self._steps        = 0
        self._frame_count  = 0
        self._current_pan  = None
        self._current_tilt = None
        self._dpan         = 0.0
        self._dtilt        = 0.0
        self._lap_count    = 1
    
    def reset(self, current_pan, current_tilt):
        self._target_idx  = 0
        self._state       = "moving"
        self._stay_count  = 0
        self._step_idx    = 0
        self._frame_count = 0
        self._lap_count   = 1
        self._current_pan  = current_pan
        self._current_tilt = current_tilt
        self._calc_steps()
    
    def _calc_steps(self):
        t_pan, t_tilt = self.angles[self._target_idx]
        self._dpan  = t_pan  - self._current_pan
        self._dtilt = t_tilt - self._current_tilt
        self._steps = max(1, int(max(abs(self._dpan),
                                     abs(self._dtilt)) / self.step_deg))
        self._step_idx = 0
    
    @property
    def target_name(self):
        return ["TL", "TR", "BR", "BL"][self._target_idx]
    
    @property
    def lap_count(self):
        return self._lap_count
    
    def update(self):
        self._frame_count += 1
        if self._frame_count % self.step_every != 0:
            return None
        
        if self._state == "moving":
            if self._step_idx < self._steps:
                self._step_idx += 1
                t = self._step_idx / self._steps
                pan  = self._current_pan  + self._dpan  * t
                tilt = self._current_tilt + self._dtilt * t
                if self._step_idx >= self._steps:
                    self._state = "staying"
                    self._stay_count = 0
                return (pan, tilt)
        elif self._state == "staying":
            self._stay_count += 1
            if self._stay_count >= self.stay_frames:
                self._current_pan, self._current_tilt = self.angles[self._target_idx]
                self._target_idx = (self._target_idx + 1) % 4
                self._state = "moving"
                self._calc_steps()
                if self._target_idx == 0:
                    self._lap_count += 1
        return None
