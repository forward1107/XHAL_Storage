"""
XHAL vision / openmv — OpenMV 视觉处理库

从 2023 电赛 E 题 OpenMV 代码提取封装，符合 XHAL 命名风格。

模块清单:
    xhal_vision_utils    — clamp / make_cmd / send_angle / pixel_to_angle
    xhal_vision_camera   — CameraConfig / camera_init / camera_skip
    xhal_vision_blob     — find_largest_blob / draw_blob / draw_target_point
    xhal_vision_rect     — RectDetector 类 + draw_frame
    xhal_vision_tracker  — LaserCenteringCtrl / RedToGreenTracker / CornerWalker
"""

from .xhal_vision_utils   import clamp, make_cmd, send_angle, pixel_to_angle
from .xhal_vision_camera  import CameraConfig, camera_init, camera_skip
from .xhal_vision_blob    import find_largest_blob, draw_blob, draw_target_point
from .xhal_vision_rect    import RectDetector, draw_frame
from .xhal_vision_tracker import (LaserCenteringCtrl, RedToGreenTracker, CornerWalker)
