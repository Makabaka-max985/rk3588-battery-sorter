from __future__ import annotations

from dataclasses import dataclass


@dataclass
class CameraConfig:
    """摄像头配置。

    width/height 为 None 时使用系统默认分辨率。
    """

    camera_id: int = 0
    width: int | None = None
    height: int | None = None
