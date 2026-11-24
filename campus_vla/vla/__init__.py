"""VLA 适配层：契约、注册表、内置实现。"""

from .base import Action, Observation, VLAAdapter
from .registry import available, build, register

__all__ = ["Action", "Observation", "VLAAdapter", "available", "build", "register"]
