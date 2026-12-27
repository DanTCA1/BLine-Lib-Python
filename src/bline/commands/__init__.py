# Lets you import classes using `from bline.<folder> import <class>` instead of `from bline.<folder>.<class> import <class>`

import importlib
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from . import bline_commands_v2 as BLineCommandsV2
    from .follow_path_v2 import FollowPathV2 as FollowPathV2
    from .pending_events import PendingEvents as PendingEvents

__all__ = [
    "BLineCommandsV2",
    "FollowPathV2",
    "PendingEvents",
]

# Map public_name -> (relative_module_path, attribute_name_or_None)
_LAZY_IMPORTS: dict[str, tuple[str, str | None]] = {
    "BLineCommandsV2": (".bline_commands_v2", None),
    "FollowPathV2": (".follow_path_v2", "FollowPathV2"),
    "PendingEvents": (".pending_events", "PendingEvents"),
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
