"""Helpers for visualizing BLine paths on a WPILib `Field2d` widget.

BLine paths are polylines, so a path can be displayed directly from
`Path.getTranslations()`.

```python
field = Field2d()
# Periodically publish using the robot's WPILib TelemetryTable:
table.log("Field", field)

BLineField.drawPath(field, scoreTwoPath)
BLineField.drawPath(field, "Leave", leavePath)
```

## How it renders (and why object names end in "Trajectory")

Each `FieldObject2d` is published as a list of poses. Elastic decides
whether to draw an object as a **connected polyline** or as **individual
pose markers** based on the object's name and size: an object is drawn as a
connected line when its NetworkTables name ends with `"trajectory"`
(case-insensitive) or when it contains more than 8 poses; otherwise it is drawn
as discrete arrow markers, one per pose.

These helpers ensure object names end in `"Trajectory"` so short
paths render as clean polylines in Elastic. Field2d requires poses, so these
helpers create display-only rotations from the polyline direction when
drawing.
"""

import threading
import weakref
from typing import Final, overload

from wpilib import Field2d
from wpimath import Pose2d, Rotation2d, Translation2d

from bline.path import Path

_POINT_EPSILON: Final[float] = 1e-6
_AUTO_PATH_OBJECT_PREFIX: Final[str] = "BLinePath"
_AUTO_PATH_OBJECT_NAMES: weakref.WeakKeyDictionary[Field2d, dict[Path, str]] = (
    weakref.WeakKeyDictionary()
)
_AUTO_OBJECT_INDICES: weakref.WeakKeyDictionary[Field2d, int] = (
    weakref.WeakKeyDictionary()
)

# Instead of using a custom lock class for the dict, store a separate lock
_AUTO_PATH_LOCK = threading.Lock()

@overload
def drawPath(field: Field2d, path: Path, /) -> str: ...
    
@overload
def drawPath(field: Field2d, objectName: str, path: Path, /) -> str: ...

def drawPath(
    field: Field2d,
    objectName_or_path: Path | str,
    path_or_none: Path | None = None
) -> str:
    """
    Draws a path's planned polyline using either a stable, generated object name,
    or the given object name.
    
    If generated, the name is unique per `Field2d` and `Path`
    instance, and repeated calls with the same field and path reuse the same
    object name.
    
    If given, the object name is trimmed, and `"Trajectory"` is appended if the
    name does not already end with that suffix case-insensitively. Reusing the
    same explicit name updates the same display slot by design.
    
    This function contains an overload, and must be called either by 
    drawPath(field, path) or drawPath(field, objectName, path).

    Args:
        field: The field widget to draw on
        objectName_or_path: Either the object name to use, or the path to draw
        path_or_none: The path to draw, if the object name is given

    Returns:
        The final `Field2d` object name used
    """
    
    if isinstance(objectName_or_path, Path):
        if path_or_none:
            raise ValueError("Only two arguments should be passed when auto-resolving the object name.")
        path = objectName_or_path
        objectName = _getOrCreateAutoObjectName(field, path)
        
    elif isinstance(objectName_or_path, str):
        if path_or_none is None:
            raise ValueError("Path must be passed as the third argument when specifying an object name.")
        path = path_or_none
        objectName = objectName_or_path
    
    else:
        raise TypeError("Arguments fit neither overload: expected (Field2d, Path) or (Field2d, str, Path).")
        
    if not field:
        raise ValueError("field must not be None")
    
    trajectoryObjectName: str = _toTrajectoryObjectName(objectName)
    field.get_object(trajectoryObjectName).set_poses(_toPoses(path.getTranslations()))
    return trajectoryObjectName

def _getOrCreateAutoObjectName(
    field: Field2d,
    path: Path
) -> str:
    with _AUTO_PATH_LOCK:
        fieldObjectNames: dict[Path, str] = _AUTO_PATH_OBJECT_NAMES.setdefault(field, {})
        existingName: str | None = fieldObjectNames.get(path)
        
        if existingName is not None:
            return existingName
        
        nextIndex: int = _AUTO_OBJECT_INDICES.get(field, 0)
        objectName: str = f"{_AUTO_PATH_OBJECT_PREFIX}{nextIndex}Trajectory"
        _AUTO_OBJECT_INDICES[field] = nextIndex + 1
        fieldObjectNames[path] = objectName
        return objectName

def _toPoses(
    points: list[Translation2d]
) -> list[Pose2d]:
    """Converts an ordered list of polyline points into poses for `Field2d`"""
    
    poses: list[Pose2d] = []
    if not points:
        return poses
    
    previousRotation: Rotation2d = Rotation2d.from_degrees(0.0)
    for i in range(len(points)):
        current: Translation2d = points[i]
        next: Translation2d | None = _findNextDistinctPoint(points, i)
        
        diff = next - current if next else Translation2d(0.0, 0.0)
        rotation = Rotation2d(diff.x, diff.y) if next else previousRotation
        poses.append(Pose2d(current, rotation))
        previousRotation = rotation
    
    return poses

def _findNextDistinctPoint(
    points: list[Translation2d],
    currentIndex: int
) -> Translation2d | None:
    current: Translation2d = points[currentIndex]
    for i in range(currentIndex + 1, len(points)):
        candidate: Translation2d = points[i]
        if (candidate - current).norm() > _POINT_EPSILON:
            return candidate
    return None

def _toTrajectoryObjectName(
    objectName: str
) -> str:
    trimmed = objectName.strip()
    if not trimmed:
        raise ValueError("objectName must not be empty or whitespace")
    if trimmed.lower().endswith("trajectory"):
        return trimmed
    return f"{trimmed}Trajectory"
