# Lets you import classes using `from bline.<folder> import <class>` instead of `from bline.<folder>.<class> import <class>`

import importlib
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from . import holonomic_rate_limiter as HolonomicRateLimiter
    from . import tank_rate_limiter as TankRateLimiter
    from .drive_type import DriveType as DriveType
    from .follower import Follower as Follower
    from .follower_session import FollowerSession as FollowerSession
    from .holonomic_controller import HolonomicController as HolonomicController
    from .rotation_progress import RotationProgress as RotationProgress
    from .tank_controller import TankController as TankController
    from .translation_guidance import TranslationGuidance as TranslationGuidance
    from .translation_progress import TranslationProgress as TranslationProgress

__all__ = [
    "DriveType",
    "Follower",
    "FollowerSession",
    "HolonomicController",
    "HolonomicRateLimiter",
    "RotationProgress",
    "TankController",
    "TankRateLimiter",
    "TranslationGuidance",
    "TranslationProgress",
]

# Map public_name -> (relative_module_path, attribute_name_or_None)
_LAZY_IMPORTS: dict[str, tuple[str, str | None]] = {
    "DriveType": (".drive_type", "DriveType"),
    "Follower": (".follower", "Follower"),
    "FollowerSession": (".follower_session", "FollowerSession"),
    "HolonomicController": (".holonomic_controller", "HolonomicController"),
    "HolonomicRateLimiter": (".holonomic_rate_limiter", None),
    "RotationProgress": (".rotation_progress", "RotationProgress"),
    "TankController": (".tank_controller", "TankController"),
    "TankRateLimiter": (".tank_rate_limiter", None),
    "TranslationGuidance": (".translation_guidance", "TranslationGuidance"),
    "TranslationProgress": (".translation_progress", "TranslationProgress"),
}


def __getattr__(name: str):
    if name in _LAZY_IMPORTS:
        module_path, attr_name = _LAZY_IMPORTS[name]
        module = importlib.import_module(module_path, __name__)
        value = module if attr_name is None else getattr(module, attr_name)
        globals()[name] = value
        return value
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def __dir__():
    return sorted(set(globals().keys()) | set(__all__))
