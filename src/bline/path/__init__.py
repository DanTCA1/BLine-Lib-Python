# Lets you import classes using `from bline.<folder> import <class>` instead of `from bline.<folder>.<class> import <class>`

import importlib
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from . import json_path_codec as JsonPathCodec
    from .drive_direction import DriveDirection as DriveDirection
    from .handoff_mode import HandoffMode as HandoffMode
    from .path import Path as Path
    from .path_types import DefaultGlobalConstraints as DefaultGlobalConstraints
    from .path_types import EventTrigger as EventTrigger
    from .path_types import PathConstraints as PathConstraints
    from .path_types import PathElement as PathElement
    from .path_types import PathElementConstraint as PathElementConstraint
    from .path_types import RangedConstraint as RangedConstraint
    from .path_types import RotationTarget as RotationTarget
    from .path_types import RotationTargetConstraint as RotationTargetConstraint
    from .path_types import TranslationTarget as TranslationTarget
    from .path_types import TranslationTargetConstraint as TranslationTargetConstraint
    from .path_types import Waypoint as Waypoint
    from .path_types import WaypointConstraint as WaypointConstraint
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
    "DefaultGlobalConstraints": (".path_types", "DefaultGlobalConstraints"),
    "DriveDirection": (".drive_direction", "DriveDirection"),
    "EventTrigger": (".path_types", "EventTrigger"),
    "HandoffMode": (".handoff_mode", "HandoffMode"),
    "JsonPathCodec": (".json_path_codec", None),
    "Path": (".path", "Path"),
    "PathConstraints": (".path_types", "PathConstraints"),
    "PathElement": (".path_types", "PathElement"),
    "PathElementConstraint": (".path_types", "PathElementConstraint"),
    "PreparedPath": (".prepared_path", "PreparedPath"),
    "ProjectDefaults": (".project_defaults", "ProjectDefaults"),
    "RangedConstraint": (".path_types", "RangedConstraint"),
    "RotationTarget": (".path_types", "RotationTarget"),
    "RotationTargetConstraint": (".path_types", "RotationTargetConstraint"),
    "TranslationTarget": (".path_types", "TranslationTarget"),
    "TranslationTargetConstraint": (".path_types", "TranslationTargetConstraint"),
    "Waypoint": (".path_types", "Waypoint"),
    "WaypointConstraint": (".path_types", "WaypointConstraint"),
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
