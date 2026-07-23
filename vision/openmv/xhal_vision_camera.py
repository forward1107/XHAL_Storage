"""
OpenMV 摄像头初始化与配置模块
======================================================================
封装摄像头传感器初始化、参数设置等通用操作。

用法:
    from xhal_vision_camera import CameraConfig, camera_init, camera_skip
"""

import sensor


class CameraConfig:
    """
    摄像头配置参数容器。
    
    用法:
        cfg = CameraConfig(
            pixformat=sensor.RGB565,
            framesize=sensor.QVGA,
            window=(0, 0, 320, 240),
            auto_gain=False,
            auto_whitebal=False,
            framebuffers=1,
        )
    """
    
    def __init__(self,
                 pixformat=sensor.RGB565,
                 framesize=sensor.QVGA,
                 window=None,           # (x, y, w, h) 或 None
                 auto_gain=False,
                 auto_whitebal=False,
                 auto_exposure=False,
                 framebuffers=1):
        self.pixformat      = pixformat
        self.framesize      = framesize
        self.window         = window
        self.auto_gain      = auto_gain
        self.auto_whitebal  = auto_whitebal
        self.auto_exposure  = auto_exposure
        self.framebuffers   = framebuffers


def camera_init(cfg=None):
    """
    初始化摄像头传感器。
    
    参数:
        cfg: CameraConfig 对象，为 None 则使用默认配置
             默认: RGB565, QVGA(320x240), 关闭自动增益/白平衡
    
    返回:
        无
    
    示例:
        camera_init()  # 默认 QVGA
        camera_init(CameraConfig(framesize=sensor.VGA, window=(0,0,320,240)))
    """
    if cfg is None:
        cfg = CameraConfig()
    
    sensor.reset()
    sensor.set_pixformat(cfg.pixformat)
    sensor.set_framesize(cfg.framesize)
    
    if cfg.window is not None:
        sensor.set_windowing(cfg.window)
    
    if cfg.framebuffers is not None:
        sensor.set_framebuffers(cfg.framebuffers)
    
    sensor.set_auto_gain(cfg.auto_gain)
    sensor.set_auto_whitebal(cfg.auto_whitebal)
    
    if hasattr(sensor, 'set_auto_exposure'):
        sensor.set_auto_exposure(cfg.auto_exposure)


def camera_skip(duration_ms=2000, callback=None):
    """
    跳过指定时间让传感器稳定，可选择逐帧回调用于显示/打印。
    
    参数:
        duration_ms: 跳过时间 (毫秒)
        callback:    每帧可选回调, 参数为 (img, frame_index)
    
    示例:
        camera_skip(2000)  # 跳过 2 秒
        camera_skip(1000, lambda img, i: print("稳定中...", i))
    """
    if callback is None:
        sensor.skip_frames(time=duration_ms)
    else:
        import time
        deadline = time.ticks_ms() + duration_ms
        i = 0
        while time.ticks_ms() < deadline:
            img = sensor.snapshot()
            callback(img, i)
            i += 1
