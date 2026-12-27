# Lets you import classes using `from bline.<folder> import <class>` instead of `from bline.<folder>.<class> import <class>`

import importlib
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from . import json_path_codec as JsonPathCodec
    from .drive_direction import DriveDirection as DriveDirection
    from .handoff_mode import HandoffMode as HandoffMode
    from .path import DefaultGlobalConstraints as DefaultGlobalConstraints
    from .path import EventTrigger as EventTrigger
    from .path import Path as Path
    from .path import PathConstraints as PathConstraints
    from .path import PathElement as PathElement
    from .path import PathElementConstraint as PathElementConstraint
    from .path import RangedConstraint as RangedConstraint
    from .path import RotationTarget as RotationTarget
    from .path import RotationTargetConstraint as RotationTargetConstraint
    from .path import TranslationTarget as TranslationTarget
    from .path import TranslationTargetConstraint as TranslationTargetConstraint
    from .path import Waypoint as Waypoint
    from .path import WaypointConstraint as WaypointConstraint
    from .prepared_path import PreparedPath as PreparedPath
    from .project_defaults import ProjectDefaults as ProjectDefaults

__all__ = [
    "DefaultGlobalConstraints",
    "DriveDirection",
    "EventTrigger",
    "HandoffMode",
    "JsonPathCodec",
    "Path",
    "PathConstraints",
    "PathElement",
    "PathElementConstraint",
    "PreparedPath",
    "ProjectDefaults",
    "RangedConstraint",
    "RotationTarget",
    "RotationTargetConstraint",
    "TranslationTarget",
    "TranslationTargetConstraint",
    "Waypoint",
    "WaypointConstraint",
]

# Map public_name -> (relative_module_path, attribute_name_or_None)
_LAZY_IMPORTS: dict[str, tuple[str, str | None]] = {
    "DefaultGlobalConstraints": (".path", "DefaultGlobalConstraints"),
    "DriveDirection": (".drive_direction", "DriveDirection"),
    "EventTrigger": (".path", "EventTrigger"),
    "HandoffMode": (".handoff_mode", "HandoffMode"),
    "JsonPathCodec": (".json_path_codec", None),
    "Path": (".path", "Path"),
    "PathConstraints": (".path", "PathConstraints"),
    "PathElement": (".path", "PathElement"),
    "PathElementConstraint": (".path", "PathElementConstraint"),
    "PreparedPath": (".prepared_path", "PreparedPath"),
    "ProjectDefaults": (".project_defaults", "ProjectDefaults"),
    "RangedConstraint": (".path", "RangedConstraint"),
    "RotationTarget": (".path", "RotationTarget"),
    "RotationTargetConstraint": (".path", "RotationTargetConstraint"),
    "TranslationTarget": (".path", "TranslationTarget"),
    "TranslationTargetConstraint": (".path", "TranslationTargetConstraint"),
    "Waypoint": (".path", "Waypoint"),
    "WaypointConstraint": (".path", "WaypointConstraint"),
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
