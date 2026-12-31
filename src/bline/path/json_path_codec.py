"""Internal codec for the public `Path` loading API."""

from __future__ import annotations

import json
import math
import sys
from collections.abc import Callable
from pathlib import Path as FilePath
from typing import TYPE_CHECKING, Final, cast, overload

import wpilib
from wpimath.geometry import Rotation2d, Translation2d
from wpiutil import json as jsonType

from bline.path import (
    DefaultGlobalConstraints,
    DriveDirection,
    EventTrigger,
    HandoffMode,
    PathConstraints,
    PathElement,
    ProjectDefaults,
    RangedConstraint,
    RotationTarget,
    TranslationTarget,
    Waypoint,
)

if TYPE_CHECKING:
    from bline.path import Path

_PATH_CONSTRAINT_KEY_ALIASES: Final[list[list[str]]] = [
    ["max_velocity_meters_per_sec"],
    ["max_acceleration_meters_per_sec2"],
    ["max_velocity_deg_per_sec"],
    ["max_acceleration_deg_per_sec2"],
    ["min_velocity_meters_per_sec"],
    ["min_velocity_deg_per_sec"],
    ["end_translation_tolerance_meters"],
    ["end_rotation_tolerance_deg"]
]

_GLOBAL_CONSTRAINT_KEY_ALIASES: Final[list[list[str]]] = [
    ["default_max_velocity_meters_per_sec", "max_velocity_meters_per_sec"],
    ["default_max_acceleration_meters_per_sec2", "max_acceleration_meters_per_sec2"],
    ["default_max_velocity_deg_per_sec", "max_velocity_deg_per_sec"],
    ["default_max_acceleration_deg_per_sec2", "max_acceleration_deg_per_sec2"],
    ["default_end_translation_tolerance_meters", "end_translation_tolerance_meters"],
    ["default_end_rotation_tolerance_deg", "end_rotation_tolerance_deg"],
    ["default_intermediate_handoff_radius_meters", "intermediate_handoff_radius_meters"]
]

_FALLBACK_GLOBAL_CONSTRAINTS: Final[DefaultGlobalConstraints] = (
    DefaultGlobalConstraints(4.5, 7.0, 720.0, 1500.0, 0.03, 2.0, 0.2)
)

def projectRoot() -> FilePath:
    try:
        return FilePath(wpilib.getDeployDirectory()) / "autos"
    except Exception:  # noqa: BLE001
        # Allows unit tests or desktop environments 
        # that don't include camera server classes.
        return FilePath("deploy/autos")

# region Path Loading

@overload
def loadPath(autosDir: FilePath, pathFileName: str, /) -> Path: ...

@overload
def loadPath(pathFileName: str, /) -> Path: ...

def loadPath(
    autos_dir_or_file: FilePath | str,
    path_file_name: str | None = None
) -> Path:
    """
    Loads a path from a JSON file in the specified or default autos directory.

    The path file should be located in a "paths" subdirectory within the autos
    directory. Global constraints are loaded from a "config.json" file in the
    autos directory.

    Args:
        autos_dir_or_file: Either the directory containing the autos
            (with paths/ subdirectory) when path_file_name is also provided, or 
            the name of the path file in the default project_root() directory.
        path_file_name: The name of the path file (including .json extension) when
            autos_dir is specified as the first argument.

    Returns:
        The loaded Path object

    Raises:
        RuntimeError: If the file cannot be read or parsed.
    """
    
    if isinstance(autos_dir_or_file, FilePath):
        if path_file_name is None:
            raise ValueError(
                "path_file_name must be provided when autos_dir is specified."
            )
        autosDir: FilePath = autos_dir_or_file
        pathFileName: str = path_file_name
    else:
        if path_file_name is not None:
            raise ValueError(
                "path_file_name should not be provided when autos_dir_or_file is a string."
            )
        autosDir: FilePath = projectRoot()
        pathFileName: str = autos_dir_or_file

    try:
        pathFile: FilePath = autosDir / "paths" / pathFileName
        
        # Read entire file to string (PathPlanner approach)
        fileContent: str = "".join(pathFile.read_text().splitlines())
        
        jsonData: dict = _jsonDict(json.loads(fileContent), "path")
        config: ProjectDefaults = loadProjectDefaults(autosDir)
        return _buildPathFromJson(jsonData, config.constraints, config.handoffMode)
    except (OSError, json.JSONDecodeError, RuntimeError, TypeError, ValueError, KeyError) as e:
        raise ValueError(f"{pathFileName}: {e}") from e

# This function has been renamed to buildPathFromJson for clarity with loadPath.
def buildPathFromJson(
    json: dict,
    defaultGlobalConstraints: DefaultGlobalConstraints | None
) -> Path:
    """
    Loads a path from a pre-parsed JSON dict with specified global constraints.
    
    Args:
        json: The JSON dict representing the path
        defaultGlobalConstraints: The global constraints to use
    
    Returns:
        The loaded Path object
    """
    return _buildPathFromJson(json, defaultGlobalConstraints)

def loadPathFromJsonString(
    pathJson: str,
    defaultGlobalConstraints: DefaultGlobalConstraints | None
) -> Path:
    """
    Loads a path from a JSON string with specified global constraints.
    
    This method is useful when the JSON data comes from a source other than a file,
    such as network communication or embedded resources.
    
    Args:
        pathJson: The JSON string representing the path
        defaultGlobalConstraints: The default global constraints to use

    Returns:
        The loaded Path object
    
    Raises:
        RuntimeError if the JSON string cannot be parsed
    """
    
    try:
        jsonData: dict = _jsonDict(json.loads(pathJson), "path")
        return _buildPathFromJson(jsonData, defaultGlobalConstraints)
    except (json.JSONDecodeError, RuntimeError) as e:
        raise RuntimeError("Failed to parse path JSON string") from e

def _buildPathFromJson(
    jsonDict: dict,
    defaultGlobalConstraints: DefaultGlobalConstraints | None,
    projectMode: HandoffMode | None = None
) -> Path:
    """
    Builds a Path object from a JSON dict and global constraints.

    Args:
        jsonDict: The JSON dict containing path data
        defaultGlobalConstraints: The default global constraints to use
        projectMode: Handoff mode to use. Defaults to None, using project defaults.

    Returns:
        The constructed Path object
    """
    
    elements: list[PathElement] = _parsePathElements(jsonDict)
    constraints: PathConstraints = _parsePathConstraints(jsonDict)
    handoffMode: HandoffMode | None = _readHandoffMode(
        jsonDict.get("handoff_mode"),
        "handoff_mode"
    )
    direction: DriveDirection = DriveDirection.FORWARD
    
    if "tank_drive_direction" in jsonDict:
        rawDirection: jsonType = jsonDict["tank_drive_direction"]
        if rawDirection == "backward":
            direction = DriveDirection.BACKWARD
        elif rawDirection != "forward":
            raise ValueError(
                f"tank_drive_direction: expected \"forward\" or \"backward\", received {rawDirection}"
            )
    
    globalConstraints: DefaultGlobalConstraints | None = defaultGlobalConstraints
    globalsJson: dict | None = (
        None
        if not jsonDict.get("default_global_constraints")
        else _jsonDict(
            jsonDict["default_global_constraints"],
            "default_global_constraints"
        )
    )
    
    if globalsJson is not None:
        globalConstraints = _parseDefaultGlobalConstraints(globalsJson)
    elif globalConstraints is None:
        config: ProjectDefaults = loadProjectDefaults(projectRoot())
        globalConstraints = config.constraints
        projectMode = config.handoffMode
    
    # Only publish shared defaults after all
    # present fields have been parsed successfully.
    from bline.path import Path

    path: Path = Path(
        elements,
        constraints,
        globalConstraints,
        projectMode
    )
    if handoffMode is not None:
        path.setHandoffMode(handoffMode)
    path.setTankDriveDirection(direction)
    return path

# endregion
# region Parsing

def _parsePathElements(jsonDict: dict) -> list[PathElement]:
    """
    Parses path elements from a JSON dict.
    
    Supports three element types:
    
    - **translation:** A position target with optional handoff radius
    - **rotation:** A holonomic rotation target with tRatio and optional profiling
    - **waypoint:** Combined translation and rotation target
    

    Args:
        jsonDict: The JSON dict containing path_elements array
    Returns:
        ArrayList of parsed PathElement objects
    """
    
    items: jsonType = jsonDict.get("path_elements")
    if not isinstance(items, list):
        raise TypeError("path_elements must be an array")
    
    elements: list[PathElement] = []
    for i, item in enumerate(items):
        context: str = f"element {i + 1}"
        element: dict = _jsonDict(item, context)
        elementType: jsonType = element.get("type")
        
        if not isinstance(elementType, str):
            raise TypeError(f"{context}.type must be a string")
        
        if elementType == "translation":
            elements.append(_translation(element, f"{context}.translation"))
        
        elif elementType == "rotation":
            elements.append(_rotation(element, f"{context}.rotation"))
            
        elif elementType == "event_trigger":
            key: jsonType = element.get("lib_key")
            if not isinstance(key, str):
                raise TypeError(f"{context}.lib_key must be a string")
            tRatio: float | None = _optionalNumber(element, "t_ratio", context)
            elements.append(EventTrigger(
                tRatio if tRatio is not None else 0.5,
                key
            ))
        
        elif elementType == "waypoint":
            elements.append(Waypoint(
                _translation(
                    _jsonDict(
                        element.get("translation_target"),
                        f"{context}.translation_target"
                    ),
                    f"{context}.translation_target"
                ),
                _rotation(
                    _jsonDict(
                        element.get("rotation_target"),
                        f"{context}.rotation_target"
                    ),
                    f"{context}.rotation_target"
                )
            ))

        else:
            raise TypeError(f"{context}.type is unsupported: {elementType}")
    
    return elements

def _translation(jsonDict: dict, context: str) -> TranslationTarget:
    return TranslationTarget(
        Translation2d(
            _number(jsonDict, "x_meters", context),
            _number(jsonDict, "y_meters", context)
        ),
        _optionalNumber(jsonDict, "intermediate_handoff_radius_meters", context),
        _readHandoffMode(jsonDict.get("handoff_mode"), f"{context}.handoff_mode")
    )
    
def _rotation(jsonDict: dict, context: str) -> RotationTarget:
    profiled: jsonType = jsonDict.get("profiled_rotation")
    if profiled is not None and not isinstance(profiled, bool):
        raise TypeError(f"{context}.profiled_rotation must be a boolean")
    
    tRatio: float | None = _optionalNumber(jsonDict, "t_ratio", context)
    return RotationTarget(
        Rotation2d(_number(jsonDict, "rotation_radians", context)),
        tRatio if tRatio is not None else 0.5,
        profiled or False
    )
    
# Renamed for clarity with python's JSONObjects being dicts.
def _jsonDict(value: jsonType, context: str) -> dict:
    if not isinstance(value, dict):
        raise TypeError(f"{context} must be a JSON dictionary")
    return value

def _number(jsonDict: dict, key: str, context: str) -> float:
    value: jsonType = jsonDict.get(key)
    if value is None:
        raise KeyError(f"{context}.{key} is missing")
    
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        raise TypeError(f"{context}.{key} must be a finite number")
    return float(value)

def _optionalNumber(jsonDict: dict, key: str, context: str) -> float | None:
    value: jsonType = jsonDict.get(key)
    return(
        None
        if value is None
        else _number(jsonDict, key, context)
    )

def _readHandoffMode(value: jsonType | None, context: str) -> HandoffMode | None:
    if value is None:
        return None
    if isinstance(value, str):
        try:
            return HandoffMode[value.upper()]
        except KeyError:
            # report with the field context below
            pass
    
    raise ValueError(f"{context} must be radius or progress")

def _parsePathConstraints(jsonDict: dict) -> PathConstraints:
    """
    Parses path constraints from a JSON dict.
    
    Constraints are optional and can include:
    - max_velocity_meters_per_sec
    - max_acceleration_meters_per_sec2
    - max_velocity_deg_per_sec
    - max_acceleration_deg_per_sec2
    - min_velocity_meters_per_sec
    - min_velocity_deg_per_sec
    - end_translation_tolerance_meters
    - end_rotation_tolerance_deg

    Args:
        jsonDict: The JSON dictionary containing constraints

    Returns:
        PathConstraints object with parsed values
    """
    
    constraints: PathConstraints = PathConstraints()
    constraintsJson: dict | None = _getNestedDict(jsonDict, "constraints")
    if constraintsJson is None:
        constraintsJson = _findBestDictContainingKeys(
            jsonDict,
            _PATH_CONSTRAINT_KEY_ALIASES
        )

    _parseConstraint(
        constraintsJson,
        jsonDict,
        "max_velocity_meters_per_sec",
        lambda v: v is None or constraints.setMaxVelocityMetersPerSec(v)
    )
    
    _parseConstraint(
        constraintsJson,
        jsonDict,
        "max_acceleration_meters_per_sec2",
        lambda v: v is None or constraints.setMaxAccelerationMetersPerSec2(v)
    )
    
    _parseConstraint(
        constraintsJson,
        jsonDict,
        "max_velocity_deg_per_sec",
        lambda v: v is None or constraints.setMaxVelocityDegPerSec(v)
    )
    
    _parseConstraint(
        constraintsJson,
        jsonDict,
        "max_acceleration_deg_per_sec2",
        lambda v: v is None or constraints.setMaxAccelerationDegPerSec2(v)
    )
    
    _parseConstraint(
        constraintsJson,
        jsonDict,
        "min_velocity_meters_per_sec",
        lambda v: v is None or constraints.setMinVelocityMetersPerSec(v)
    )
    
    _parseConstraint(
        constraintsJson,
        jsonDict,
        "min_velocity_deg_per_sec",
        lambda v: v is None or constraints.setMinVelocityDegPerSec(v)
    )
    
    endTranslationTolerance: jsonType | None = _lookupValueByKeys(
        constraintsJson,
        jsonDict,
        "end_translation_tolerance_meters"
    )
    if (
        endTranslationTolerance is not None 
        and _finiteConstraint(
            endTranslationTolerance,
            "end_translation_tolerance_meters"
        )
    ):
        constraints.setEndTranslationToleranceMeters(
            cast(float, endTranslationTolerance)
        )
    
    endRotationTolerance: jsonType | None = _lookupValueByKeys(
        constraintsJson,
        jsonDict,
        "end_rotation_tolerance_deg"
    )
    if (
        endRotationTolerance is not None 
        and _finiteConstraint(
            endRotationTolerance,
            "end_rotation_tolerance_deg"
        )
    ):
        constraints.setEndRotationToleranceDeg(
            cast(float, endRotationTolerance)
        )
    
    return constraints

def _parseDefaultGlobalConstraints(jsonDict: dict) -> DefaultGlobalConstraints:
    """
    Parses default global constraints from a JSON dict.

    Args:
        jsonDict: The JSON dict containing global constraint values

    Returns:
        DefaultGlobalConstraints with all required values
    """
    
    constraintsJson: dict | None = _getNestedDict(jsonDict, "kinematic_constraints")
    if constraintsJson is None:
        constraintsJson = _findBestDictContainingKeys(
            jsonDict,
            _GLOBAL_CONSTRAINT_KEY_ALIASES
        )
    
    dMaxVelMps: float = _readDoubleConstraintValue(
        constraintsJson,
        jsonDict,
        "default_max_velocity_meters_per_sec",
        _FALLBACK_GLOBAL_CONSTRAINTS.maxVelocityMetersPerSec,
        "max_velocity_meters_per_sec"
    )
    dMaxAccMps2: float = _readDoubleConstraintValue(
        constraintsJson,
        jsonDict,
        "default_max_acceleration_meters_per_sec2",
        _FALLBACK_GLOBAL_CONSTRAINTS.maxAccelerationMetersPerSec2,
        "max_acceleration_meters_per_sec2"
    )
    dMaxVelDeg: float = _readDoubleConstraintValue(
        constraintsJson,
        jsonDict,
        "default_max_velocity_deg_per_sec",
        _FALLBACK_GLOBAL_CONSTRAINTS.maxVelocityDegPerSec,
        "max_velocity_deg_per_sec"
    )
    dMaxAccDeg2: float = _readDoubleConstraintValue(
        constraintsJson,
        jsonDict,
        "default_max_acceleration_deg_per_sec2",
        _FALLBACK_GLOBAL_CONSTRAINTS.maxAccelerationDegPerSec2,
        "max_acceleration_deg_per_sec2"
    )
    endTransTol: float = _readDoubleConstraintValue(
        constraintsJson,
        jsonDict,
        "default_end_translation_tolerance_meters",
        _FALLBACK_GLOBAL_CONSTRAINTS.endTranslationToleranceMeters,
        "end_translation_tolerance_meters"
    )
    endRotTolDeg: float = _readDoubleConstraintValue(
        constraintsJson,
        jsonDict,
        "default_end_rotation_tolerance_deg",
        _FALLBACK_GLOBAL_CONSTRAINTS.endRotationToleranceDeg,
        "end_rotation_tolerance_deg"
    )
    handoffRadius: float = _readDoubleConstraintValue(
        constraintsJson,
        jsonDict,
        "default_intermediate_handoff_radius_meters",
        _FALLBACK_GLOBAL_CONSTRAINTS.intermediateHandoffRadiusMeters,
        "intermediate_handoff_radius_meters"
    )
    
    return DefaultGlobalConstraints(
        dMaxVelMps,
        dMaxAccMps2,
        dMaxVelDeg,
        dMaxAccDeg2,
        endTransTol,
        endRotTolDeg,
        handoffRadius
    )
    
def _parseConstraint(
    constraintJson: dict | None,
    rootJson: dict,
    key: str,
    setter: Callable[[list[RangedConstraint] | None], object]
) -> None:
    """
    Parses a ranged constraint array from JSON.

    Args:
        constraintJson: The constraints JSON dict
        rootJson: The root JSON dict
        key: The key for the constraint array
        setter: Consumer to set the parsed constraint values
    """
    
    arrObj: jsonType | None = _lookupValueByKeys(constraintJson, rootJson, key)
    if arrObj is None:
        return
    if not isinstance(arrObj, list):
        raise TypeError(f"constraints.{key} must be an array")
    if len(arrObj) == 0:
        return
    
    rangedConstraintList: list[RangedConstraint] = []
    for i, item in enumerate(arrObj):
        context: str = f"constraints.{key}[{i}]"
        rcJson: dict = _jsonDict(item, context)
        value: float | None = _toFloat(rcJson.get("value"))
        startOrdinal: int | None = _toInt(rcJson.get("start_ordinal"))
        endOrdinal: int | None = _toInt(rcJson.get("end_ordinal"))
        if value is None or not math.isfinite(value):
            raise ValueError(f"{context}.value must be a finite number")
        if startOrdinal is None:
            raise ValueError(f"{context}.start_ordinal must be an integer")
        if endOrdinal is None:
            raise ValueError(f"{context}.end_ordinal must be an integer")
        rangedConstraintList.append(RangedConstraint(value, startOrdinal, endOrdinal))
    
    if rangedConstraintList:
        setter(rangedConstraintList)

def loadGlobalConstraints(autosDir: FilePath) -> DefaultGlobalConstraints:
    """
    Loads global constraints from a config.json file in the specified directory.
    
    The config.json file should contain default values for all constraint types:
    - default_max_velocity_meters_per_sec
    - default_max_acceleration_meters_per_sec2
    - default_max_velocity_deg_per_sec
    - default_max_acceleration_deg_per_sec2
    - default_end_translation_tolerance_meters
    - default_end_rotation_tolerance_deg
    - default_intermediate_handoff_radius_meters

    Args:
        autosDir: The directory containing config.json

    Returns:
        DefaultGlobalConstraints loaded from the config file
        
    Raises:
        RuntimeError if the config file cannot be read or parsed
    """
    
    return loadProjectDefaults(autosDir).constraints

def loadProjectDefaults(autosDir: FilePath) -> ProjectDefaults:
    try:
        config: FilePath = autosDir / "config.json"
        
        # Read entire file to string (PathPlanner approach)
        fileContent: str = "".join(config.read_text().splitlines())
        
        jsonDict = _jsonDict(json.loads(fileContent), "config")
        defaults: DefaultGlobalConstraints = _parseDefaultGlobalConstraints(jsonDict)
        mode: HandoffMode = _readHandoffMode(
            _lookupValueByKeys(
                _getNestedDict(jsonDict, "kinematic_constraints"),
                jsonDict,
                "default_handoff_mode"
            ),
            "default_handoff_mode"
        ) or HandoffMode.RADIUS
        
        return ProjectDefaults(defaults, mode)
    except (OSError, json.JSONDecodeError, RuntimeError) as e:
        raise RuntimeError(f"config.json: {e}") from e

# endregion
# region Helpers

# Renamed for clarity with python's JSONObjects being dicts.
def _getNestedDict(jsonDict: dict, key: str) -> dict | None:
    val: jsonType = jsonDict.get(key)
    if isinstance(val, dict):
        return val
    return None

def _lookupValueByKeys(
    preferredContainer: dict | None,
    rootJson: dict,
    *keys: str
) -> jsonType | None:
    for key in keys:
        preferred: jsonType | None = _lookupDirect(preferredContainer, key)
        if preferred is not None:
            return preferred
        
    for key in keys:
        direct: jsonType | None = _lookupDirect(rootJson, key)
        if direct is not None:
            return direct
    
    for key in keys:
        recursive: jsonType | None = _findFirstValueByKey(rootJson, key)
        if recursive is not None:
            return recursive

    return None

def _lookupDirect(jsonDict: dict | None, key: str) -> jsonType | None:
    if jsonDict is None or not key in jsonDict:
        return None
    
    value: jsonType = jsonDict.get(key)
    return value if value is not None else None

def _findFirstValueByKey(node: jsonType, key: str) -> jsonType | None:
    if isinstance(node, dict):
        if key in node:
            value: jsonType = node.get(key)
            if value is not None:
                return value
        for child in node.values():
            found: jsonType | None = _findFirstValueByKey(child, key)
            if found is not None:
                return found
    
    elif isinstance(node, list):
        for child in node:
            found: jsonType | None = _findFirstValueByKey(child, key)
            if found is not None:
                return found
    
    return None

# Renamed for clarity with python's JSONObjects being dicts.
def _findBestDictContainingKeys(
    rootJson: dict,
    keyAliases: list[list[str]]
) -> dict | None:
    objects: list[dict] = []
    _collectJsonDicts(rootJson, objects)
    
    best: dict | None = None
    bestScore: int = 0
    for candidate in objects:
        score: int = _countMatchingKeys(candidate, keyAliases)
        if score > bestScore:
            bestScore = score
            best = candidate
    
    return best

# Renamed for clarity with python's JSONObjects being dicts.
def _collectJsonDicts(node: jsonType, out: list[dict]) -> None:
    if isinstance(node, dict):
        out.append(node)
        for child in node.values():
            _collectJsonDicts(child, out)
    
    elif isinstance(node, list):
        for child in node:
            _collectJsonDicts(child, out)

def _countMatchingKeys(jsonDict: dict, keyAliases: list[list[str]]) -> int:
    score: int = 0
    for aliases in keyAliases:
        if any(alias in jsonDict for alias in aliases):
            score += 1
    return score

def _toFloat(value: jsonType | None) -> float | None:
    if isinstance(value, (int, float)):
        return float(value)
    
    if isinstance(value, str):
        try:
            return float(value.strip())
        except ValueError:
            return None
    
    return None

def _toInt(value: jsonType | None) -> int | None:
    if isinstance(value, (int, float)):
        ordinal: float = float(value)
        if not math.isfinite(ordinal) or ordinal != round(ordinal):
            return None
        return int(ordinal)
    
    if isinstance(value, str):
        try:
            return int(value.strip())
        except ValueError:
            return None
    
    return None

def _finiteConstraint(value: jsonType, field: str) -> float:
    parsed: float | None = _toFloat(value)
    if parsed is None or not math.isfinite(parsed):
        raise TypeError(f"constraints.{field} must be a finite number")
    
    return parsed

def _readDoubleConstraintValue(
    preferredContainer: dict | None,
    rootJson: dict,
    primaryKey: str,
    fallbackValue: float,
    *aliases: str
):
    keys: list[str] = [primaryKey, *aliases]
    
    raw: jsonType | None = _lookupValueByKeys(preferredContainer, rootJson, *keys)
    if raw is None:
        print(
            f"BLine JsonPathCodec: Missing constraint key '{primaryKey}',",
            f"using fallback value {fallbackValue}",
            file=sys.stderr
        )
        return fallbackValue
    
    parsed: float | None = _toFloat(raw)
    if parsed is None or not math.isfinite(parsed):
        raise TypeError(f"{primaryKey} must be a finite number")
    
    return parsed

# endregion
