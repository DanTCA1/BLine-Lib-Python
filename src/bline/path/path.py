import math
from collections.abc import Callable, Iterable
from dataclasses import dataclass, replace
from logging import Logger, getLogger
from pathlib import Path as FilePath
from typing import Final, Self, cast, overload

from wpimath.geometry import Pose2d, Rotation2d, Translation2d

from bline.field import FlippingUtil
from bline.path import (
    DefaultGlobalConstraints,
    DriveDirection,
    EventTrigger,
    HandoffMode,
    JsonPathCodec,
    PathConstraints,
    PathElement,
    PathElementConstraint,
    ProjectDefaults,
    RangedConstraint,
    RotationTarget,
    RotationTargetConstraint,
    TranslationTarget,
    TranslationTargetConstraint,
    Waypoint,
    WaypointConstraint,
)

# region Path

class Path:
    """
    Represents a path that a robot can follow,
    consisting of translation and rotation targets.

    A Path is composed of `PathElement` objects that define where the robot should
    go (translation targets) and what holonomic rotation it should have
    (rotation targets). These can be combined into waypoints for convenience.

    ## Path Elements
    - `TranslationTarget` - A position on the field the robot should drive through
    - `RotationTarget` - A holonomic rotation the robot should achieve at a certain
        point along a segment
    - `Waypoint` - A combined translation and rotation target

    ## Constraints
    Paths support both path-specific constraints (`PathConstraints`) and global
    default constraints (`DefaultGlobalConstraints`). Path-specific constraints
    override global defaults when specified.

    ## Creating Paths
    Paths can be created programmatically or loaded from JSON files:
    ```python
        # Programmatic path creation
        path: Path = Path([
            Waypoint(Pose2d(1, 1, Rotation2d.fromDegrees(0))),
            TranslationTarget(2, 2),
            RotationTarget(Rotation2d.fromDegrees(90), 0.5),
            Waypoint(Pose2d(3, 1, Rotation2d.fromDegrees(180)))
        ])

        # Load from JSON file
        path = Path.fromJsonFile("myPath")  # loads from deploy/autos/paths/myPath.json
    ```

    ## Alliance Flipping
    Paths can be flipped to the opposite alliance side using `flip()` and
    `undoFlip()`. This uses `FlippingUtil` to transform coordinates.
    """
    
    _logger: Final[Logger] = getLogger(__name__)
    
    _pathElements: list[PathElement]
    _pathConstraints: PathConstraints
    # The numerical defaults are loaded lazily when the first path needs them.
    @dataclass(frozen=True)
    class _DefaultState:
        constraints: DefaultGlobalConstraints | None
        handoffMode: HandoffMode
    
    _defaultState: _DefaultState = _DefaultState(None, HandoffMode.RADIUS)
    _flipped: bool = False
    _mirrored: bool = False
    _handoffMode: HandoffMode | None = None
    _tankDriveDirection: DriveDirection = DriveDirection.FORWARD
    
    @classmethod
    def setDefaultHandoffMode(cls, mode: HandoffMode) -> None:
        """
        Sets the project-wide fallback;
        active followers retain their resolved settings.
        """
        cls._defaultState = replace(cls._defaultState, handoffMode=mode)
    
    def setTankDriveDirection(self, direction: DriveDirection) -> Self:
        """
        Selects the default travel direction for tank followers of this path.
        Backward means rear-first travel in the same element order; headings
        and pose reset are unchanged. Active executions retain their snapshot.
        Holonomic followers ignore this property.
        
        Args:
            direction: forward or backward travel (not None)
        Returns:
            this path
        """
        self._tankDriveDirection = direction
        return self
    
    def getTankDriveDirection(self) -> DriveDirection:
        """
        Returns:
            this path's tank travel direction;
            forward for paths without a saved direction
        """
        return self._tankDriveDirection
    
    @classmethod
    def getDefaultHandoffMode(cls) -> HandoffMode:
        """
        Returns:
            the project-wide default handoff mode
        """
        return cls._defaultState.handoffMode
    
    def setHandoffMode(self, mode: HandoffMode) -> Self:
        """
        Overrides the default handoff mode for this path.
        Args:
            mode: the new handoff mode
        Returns:
            this path
        """
        self._handoffMode = mode
        return self
    
    def clearHandoffMode(self) -> Self:
        """
        Inherits the project default handoff mode
        
        Returns:
            this path
        """
        self._handoffMode = None
        return self

    def getHandoffMode(self) -> HandoffMode | None:
        """
        Returns:
            this path's optional handoff-mode override
        """
        
        return self._handoffMode
    
    class _UNSET: ...
    
    _DEFAULT = _UNSET()
    
    def __init__(
        self,
        pathElements: list[PathElement],
        constraints: PathConstraints | None = None,
        globalConstraints: DefaultGlobalConstraints | None | _UNSET = _DEFAULT,
        _mode: HandoffMode | None = None
    ) -> None:
        """
        Creates a new Path with the specified elements, along with 
        optional constraints and global defaults. _mode is for internal use,
        and should be set with `setHandoffMode()` instead of passed to the
        constructor.

        Args:
            pathElements: The list of path elements defining the path
            constraints: Path-specific constraints. Defaults to None
                (use project defaults).
            globalConstraints: Global constraint defaults (can be None to
                load from config). Defaults to _UNSET (uses existing project
                defaults).
            _mode: Internal use only. Defaults to None (use project default).

        Raises:
            TypeError: if PathElements is None.
            RuntimeError: if defaultGlobalConstraints is None and config cannot
                be loaded.
        """
        if isinstance(globalConstraints, self._UNSET):
            globalConstraints = self._defaultState.constraints
        
        settings: ProjectDefaults = (
            self.loadProjectDefaults(JsonPathCodec.projectRoot())
            if globalConstraints is None
            else ProjectDefaults(
                globalConstraints,
                _mode or self.getDefaultHandoffMode()
            )
        )
        self._pathElements = pathElements.copy()
        self._pathConstraints = constraints or PathConstraints()
        self.setProjectDefaults(settings)
    
    @overload
    @classmethod
    def fromJsonFile(
        cls,
        autosDir: FilePath,
        pathFileName: str,
        /
    ) -> Self: ...
    
    @overload
    @classmethod
    def fromJsonFile(
        cls,
        pathFileName: str,
        /
    ) -> Self: ...
    
    @classmethod
    def fromJsonFile(
        cls,
        autosDir_or_pathFileName: FilePath | str,
        pathFileName_or_None: str | None = None
    ) -> Self:
        """
        Loads a Path from a JSON file.

        Args:
            autosDir_or_pathFileName: The directory containing the JSON file,
                or the path file name if autosDir is omitted (omitting autosDir
                loads the file from `deploy/autos/paths/<pathFileName>.json`).
            pathFileName_or_None: The name of the JSON file to load, or None if
                autosDir is omitted.

        Raises:
            TypeError: if the parameters don't match the 2 specified overloads.

        Returns:
            The loaded Path object from the specified JSON file.
        """
        
        if isinstance(autosDir_or_pathFileName, FilePath):
            if pathFileName_or_None is None:
                raise TypeError(
                    "pathFileName cannot be None when autosDir is provided"
                )
            autosDir: FilePath = autosDir_or_pathFileName
            pathFileName: str = pathFileName_or_None
        else:
            if pathFileName_or_None is not None:
                raise TypeError(
                    "pathFileName should not be provided when autosDir is omitted"
                )
            autosDir = JsonPathCodec.projectRoot()
            pathFileName = autosDir_or_pathFileName
        
        instance = cls.__new__(cls)
        loaded: Path = JsonPathCodec.loadPath(
            autosDir,
            pathFileName
            if pathFileName.endswith(".json")
            else f"{pathFileName}.json"
        )
        instance._pathElements = loaded._pathElements
        instance._pathConstraints = loaded._pathConstraints
        instance._handoffMode = loaded._handoffMode
        instance._tankDriveDirection = loaded._tankDriveDirection
        # Globals are static and already copied
    
        return instance
    
    @classmethod
    def fromJson(
        cls,
        jsonString: str,
        defaults: DefaultGlobalConstraints | None = None
    ) -> "Path":
        """
        Loads authored path data from JSON text;
        executable structure is validated when following.

        Args:
            jsonString: path JSON text
            defaults: project defaults, or None to load project configuration

        Returns:
            the authored path
        """
        
        return JsonPathCodec.loadPathFromJsonString(jsonString, defaults)
    
    @classmethod
    def loadGlobalConstraints(
        cls,
        autosDir: FilePath
    ) -> DefaultGlobalConstraints:
        """
        Reads numerical defaults from config.json without applying them or
        changing handoff mode. Use `loadProjectDefaults(File)` to obtain the
        complete project configuration.

        Args:
            autosDir: project directory containing config.json

        Returns:
            loaded motion constraints
        """
        return JsonPathCodec.loadGlobalConstraints(autosDir)
    
    @classmethod
    def loadProjectDefaults(
        cls,
        autosDir: FilePath
    ) -> ProjectDefaults:
        """
        Reads numerical constraints and the default handoff mode from
        config.json without applying them.
        
        ```python
        defaults: ProjectDefaults = Path.loadProjectDefaults(
            autosDirectory
        )
        Path.setProjectDefaults(defaults)
        ```

        Args:
            autosDir: directory containing config.json

        Returns:
            the complete project defaults;
            a missing handoff mode resolves to Radius
        
        Raises:
            RuntimeError if the configuration cannot be read or parsed
        """
        return JsonPathCodec.loadProjectDefaults(autosDir)
    
    @classmethod
    def setProjectDefaults(
        cls,
        defaults: ProjectDefaults
    ) -> None:
        """
        Installs numerical defaults and the handoff mode together for subsequent
        path executions. Does not modify authored overrides or active executions.
        Numerical validity is checked when following or explicitly calling
        `isValid()`, not while configuring defaults.

        Args:
            defaults: complete project defaults (not None)
        """
        cls._defaultState = cls._DefaultState(
            defaults.constraints, defaults.handoffMode
        )
    
    @classmethod
    def currentProjectDefaults(cls) -> ProjectDefaults:
        state: Path._DefaultState = cls._defaultState
        if state.constraints is None:
            raise TypeError("Project defaults have not been loaded yet")
        
        return ProjectDefaults(
            state.constraints,
            state.handoffMode
        )
    
    def isValid(self) -> bool:
        """
        Checks the current elements and resolved motion constraints without
        changing the path or logging. Following uses the same validation on a
        fresh snapshot at each execution. Construction and editing do not require
        a valid path. Follower-specific options are checked at execution instead.

        Returns:
            whether the current path can be prepared for following
        """
        
        from bline.path import PreparedPath

        return PreparedPath.validationError(self) is None
    
    def elementValidationError(self) -> str | None:
        if not self._pathElements:
            return "Path has no destination"
        
        last: PathElement = self._pathElements[-1]
        if not isinstance(last, (Waypoint, TranslationTarget)):
            return "The last element must be a waypoint or translation target"

        for i, element in enumerate(self._pathElements):
            if element is None:
                return f"Element {i} is None"
            
            if (
                isinstance(element, Waypoint) and (
                    element.translationTarget is None
                    or element.rotationTarget is None
                )
            ):
                return f"Element {i} has an incomplete waypoint"
            
            translation: TranslationTarget | None = (
                element.translationTarget
                if isinstance(element, Waypoint)
                else (
                    element
                    if isinstance(element, TranslationTarget)
                    else None
                )
            )
            rotation: RotationTarget | None = (
                element.rotationTarget
                if isinstance(element, Waypoint)
                else (
                    element
                    if isinstance(element, RotationTarget)
                    else None
                )
            )
            
            if translation is not None and (
                translation.translation is None
                or not math.isfinite(translation.translation.x)
                or not math.isfinite(translation.translation.y)
                or (
                    translation.intermediateHandoffRadiusMeters is not None
                    and (
                        not math.isfinite(
                            translation.intermediateHandoffRadiusMeters
                        )
                        or translation.intermediateHandoffRadiusMeters < 0
                    )
                )
            ):
                return f"Element {i} has an invalid translation target or handoff distance"
            
            if rotation is not None and (
                rotation.rotation is None
                or not math.isfinite(rotation.rotation.radians())
                or not math.isfinite(rotation.tRatio)
                or rotation.tRatio < 0
                or rotation.tRatio > 1
            ):
                return f"Element {i} has an invalid rotation target"

            if isinstance(element, EventTrigger) and (
                not math.isfinite(element.tRatio)
                or element.tRatio < 0
                or element.tRatio > 1
                or element.libKey is None
            ):
                return f"Element {i} has an invalid event key or progress"
        
        return None
    
    def hasAuthoredStart(self) -> bool:
        """
        A single destination supplies no authored start.
        Neither do leading rotation/event elements.
        """
        
        return(
            len(self._pathElements) > 1
            and isinstance(self._pathElements[0], (Waypoint, TranslationTarget))
        )
    
    @classmethod
    def getDefaultGlobalConstraints(cls) -> DefaultGlobalConstraints:
        """
        Gets a copy of the current default global constraints.

        Returns:
            A copy of the default global constraints
        Raises:
            RuntimeException if the default global constraints have not been loaded yet
        """
        if cls._defaultState is None:
            raise RuntimeError("Default global constraints have not been loaded yet")
        
        return cast(
            DefaultGlobalConstraints,
            cls._defaultState.constraints
        ).copy()

    @classmethod
    def setDefaultGlobalConstraints(
        cls,
        defaultGlobalConstraints: DefaultGlobalConstraints
    ) -> None:
        """
        Sets the default global constraints used by all paths.
        
        This is a static method that affects subsequent executions of all paths.
        Active executions keep their resolved defaults.

        Args:
            defaultGlobalConstraints: The new global constraints
        
        Raises:
            TypeError: if defaultGlobalConstraints is None
        """        
        cls._defaultState = cls._DefaultState(
            defaultGlobalConstraints.copy(),
            cls.getDefaultHandoffMode()
        )
    
    def getPathConstraints(self) -> PathConstraints:
        """
        Gets a copy of this path's constraints.

        Returns:
            A copy of the path constraints
        """
        return self._pathConstraints.copy()

    def setPathConstraints(self, pathConstraints: PathConstraints) -> None:
        """
        Sets this path's constraints.

        Args:
            pathConstraints: The new path constraints
        
        Raises:
            TypeError: if pathConstraints is None
        """        
        self._pathConstraints = pathConstraints.copy()
    
    def getEndTranslationToleranceMeters(self) -> float:
        """
        Gets the end translation tolerance, using path-specific if set,
        otherwise global default.

        Returns:
            The end translation tolerance in meters
        """
        return(
            self._pathConstraints.endTranslationToleranceMeters
            or cast(
                DefaultGlobalConstraints,
                self._defaultState.constraints
            ).endTranslationToleranceMeters
        )
    
    def getEndRotationToleranceDeg(self) -> float:
        """
        Gets the end rotation tolerance, using path-specific if set,
        otherwise global default.

        Returns:
            The end rotation tolerance in degrees
        """
        
        return(
            self._pathConstraints.endRotationToleranceDeg
            or cast(
                DefaultGlobalConstraints,
                self._defaultState.constraints
            ).endRotationToleranceDeg
        )
    
    def addPathElement(self, pathElement: PathElement) -> Self:
        """
        Adds a path element to the end of this path.

        Args:
            pathElement: The element to add
        Returns:
            This path for chaining
        """
        self._pathElements.append(pathElement)
        return self

    def getElement(self, index: int) -> PathElement:
        """
        Gets a path element by index.

        Args:
            index: The index of the element
        Returns:
            The path element at the specified index
        Raises:
            IndexError: if the index is out of range
        """
        if index >= 0 and index < len(self._pathElements):
            return self._pathElements[index]
        
        raise IndexError("Index out of range")
    
    def setElement(self, index: int, element: PathElement) -> None:
        """
        Sets a path element at the specified index.

        Args:
            index: The index to set
            element: The new element
        Raises:
            IndexError: if the index is out of range
        """
        if index >= 0 and index < len(self._pathElements):
            self._pathElements[index] = element
            return
        
        raise IndexError("Index out of range")
    
    def removeElement(self, index: int) -> PathElement:
        """
        Removes and returns a path element at the specified index.

        Args:
            index: The index of the element to remove
        Returns:
            The removed element
        Raises:
            IndexError: if the index is out of range
        """
        if index >= 0 and index < len(self._pathElements):
            return self._pathElements.pop(index)
        
        raise IndexError("Index out of range")
    
    def reorderElements(self, newOrder: list[int]) -> Self:
        """
        Reorders the path elements according to the specified order.

        Args:
            newOrder: List of indices specifying the new order
        Returns:
            This path for chaining
        Raises:
            ValueError: if newOrder is not a permutation of all existing indices
        """
        
        if newOrder is None or len(newOrder) != len(self._pathElements):
            raise ValueError("New order must match elements length")
        
        seen: list[bool] = [False] * len(self._pathElements)
        reordered: list[PathElement] = []
        for i in newOrder:
            if i is None or i<0 or i>=len(seen):
                raise ValueError(f"New order contains an invalid element index: {i}")
            if seen[i]:
                raise ValueError(f"New order repeats element index: {i}")
            seen[i] = True
            reordered.append(self._pathElements[i])

        self._pathElements = reordered
        return self

    def getPathElements(self) -> list[PathElement]:
        """
        Gets a copy of all path elements.

        Returns:
            A new list containing all path elements
        """
        return self._pathElements.copy()
    
    def getTranslations(self) -> list[Translation2d]:
        """
        Gets the ordered translations that make up this path's polyline.
        
        The translations are taken from translation targets, with waypoints
        expanded automatically. Rotation targets and event triggers are ignored
        because they do not add vertices to the path polyline. Coordinates reflect
        this path's current flip/mirror state.
        
        Returns:
            Ordered translations for this path, or an empty list if the path is
            invalid
        """
        
        translations: list[Translation2d] = []
        if self.elementValidationError() is not None:
            return translations
        
        for element in self._pathElements:
            if isinstance(element, TranslationTarget):
                translations.append(element.translation)
            elif isinstance(element, Waypoint):
                translations.append(element.translationTarget.translation)
        
        return translations

    def setPathElements(self, pathElements: list[PathElement]) -> None:
        """
        Sets the path elements, replacing all existing elements.

        Args:
            pathElements: The new list of path elements
        Raises:
            TypeError: if pathElements is None
        """
        self._pathElements = pathElements.copy()
    
    
    @dataclass(frozen=True)
    class _ResolvedConstraintValue:
        maxValue: float
        minValue: float
    
    def _findRangedConstraintValue(
        self,
        constraints: Iterable[RangedConstraint] | None,
        ordinal: int
    ) -> float | None:
        if constraints is None:
            return None
        
        for constraint in constraints:
            if (
                constraint.startOrdinal <= ordinal
                and constraint.endOrdinal >= ordinal
            ):
                return constraint.value
        
        return None
    
    def _resolveConstraintValue(
        self,
        label: str,
        ordinal: int,
        maxConstraints: Iterable[RangedConstraint] | None,
        minConstraints: Iterable[RangedConstraint] | None,
        globalMaxValue: float,
        reportWarnings: bool
    ) -> _ResolvedConstraintValue:
        maxValue: float | None = (
            self._findRangedConstraintValue(maxConstraints, ordinal)
        )
        if maxValue is None:
            maxValue = globalMaxValue
            
        minValue: float | None = (
            self._findRangedConstraintValue(minConstraints, ordinal)
        )
        if minValue is None:
            minValue = 0.0
        
        if minValue > maxValue:
            if reportWarnings:
                self._logger.warning(
                    f"Path constraint conflict for {label} at ordinal {ordinal}: "
                    f"minimum {minValue} exceeds maximum {maxValue}; using global "
                    f"default {globalMaxValue} and disabling the minimum baseline"
                )
            
            return self._ResolvedConstraintValue(globalMaxValue, 0.0)
        
        return self._ResolvedConstraintValue(maxValue, minValue)
    
    def _resolveMaxConstraintValue(
        self,
        maxConstraints: Iterable[RangedConstraint] | None,
        ordinal: int,
        globalMaxValue : float
    ) -> float:
        
        output: float | None = self._findRangedConstraintValue(
            maxConstraints, ordinal
        )
        
        if output is None:
            return globalMaxValue
        return output
    
    def getPathElementsWithConstraints(
        self,
        defaultGlobalConstraints: DefaultGlobalConstraints | None = None,
        reportWarnings: bool = True
    ) -> list[tuple[PathElement, PathElementConstraint | None]]:
        """
        Gets all path elements paired with their computed constraints.
        
        This method resolves which constraints apply to each element based on
        path-specific constraints and global defaults. Recommended to call
        this method with no parameters to let everything auto-resolve.

        Args:
            defaultGlobalConstraints: Default global constraints to use.
                Defaults to None (resolve automatically).
            reportWarnings: Whether to log constraint warnings. Defaults to True.

        Returns:
            List of (PathElement, PathElementConstraint | None) pairs
        """
        
        if defaultGlobalConstraints is None:
            defaultGlobalConstraints = cast(
                DefaultGlobalConstraints,
                self._defaultState.constraints
            )

        if self.elementValidationError() is not None:
            return []
        
        elementsWithConstraints: list[tuple[
            PathElement, PathElementConstraint | None
        ]] = []
        translationOrdinal: int = 0
        rotationOrdinal: int = 0
        for element in self._pathElements:
            if isinstance(element, Waypoint):
                translationVelocity: Path._ResolvedConstraintValue = (
                    self._resolveConstraintValue(
                        "translational velocity",
                        translationOrdinal,
                        self._pathConstraints.maxVelocityMetersPerSec,
                        self._pathConstraints.minVelocityMetersPerSec,
                        defaultGlobalConstraints.maxVelocityMetersPerSec,
                        reportWarnings
                    )
                )
                translationAcceleration: float = self._resolveMaxConstraintValue(
                    self._pathConstraints.maxAccelerationMetersPerSec2,
                    translationOrdinal,
                    defaultGlobalConstraints.maxAccelerationMetersPerSec2
                )
                rotationVelocity: Path._ResolvedConstraintValue = (
                    self._resolveConstraintValue(
                        "rotation velocity",
                        rotationOrdinal,
                        self._pathConstraints.maxVelocityDegPerSec,
                        self._pathConstraints.minVelocityDegPerSec,
                        defaultGlobalConstraints.maxVelocityDegPerSec,
                        reportWarnings
                    )
                )
                rotationAcceleration: float = self._resolveMaxConstraintValue(
                    self._pathConstraints.maxAccelerationDegPerSec2,
                    rotationOrdinal,
                    defaultGlobalConstraints.maxAccelerationDegPerSec2
                )
                
                elementsWithConstraints.append((
                    element,
                    WaypointConstraint(
                        translationVelocity.maxValue,
                        translationAcceleration,
                        rotationVelocity.maxValue,
                        rotationAcceleration,
                        translationVelocity.minValue,
                        rotationVelocity.minValue
                    )
                ))
                translationOrdinal += 1
                rotationOrdinal += 1
                
            elif isinstance(element, TranslationTarget):
                translationVelocity: Path._ResolvedConstraintValue = (
                    self._resolveConstraintValue(
                        "translational velocity",
                        translationOrdinal,
                        self._pathConstraints.maxVelocityMetersPerSec,
                        self._pathConstraints.minVelocityMetersPerSec,
                        defaultGlobalConstraints.maxVelocityMetersPerSec,
                        reportWarnings
                    )
                )
                translationAcceleration: float = self._resolveMaxConstraintValue(
                    self._pathConstraints.maxAccelerationMetersPerSec2,
                    translationOrdinal,
                    defaultGlobalConstraints.maxAccelerationMetersPerSec2
                )
                elementsWithConstraints.append((
                    element,
                    TranslationTargetConstraint(
                        translationVelocity.maxValue,
                        translationAcceleration,
                        translationVelocity.minValue
                    )
                ))
                translationOrdinal += 1
                
            elif isinstance(element, RotationTarget):
                rotationVelocity: Path._ResolvedConstraintValue = (
                    self._resolveConstraintValue(
                        "rotation velocity",
                        rotationOrdinal,
                        self._pathConstraints.maxVelocityDegPerSec,
                        self._pathConstraints.minVelocityDegPerSec,
                        defaultGlobalConstraints.maxVelocityDegPerSec,
                        reportWarnings
                    )
                )
                rotationAcceleration: float = self._resolveMaxConstraintValue(
                    self._pathConstraints.maxAccelerationDegPerSec2,
                    rotationOrdinal,
                    defaultGlobalConstraints.maxAccelerationDegPerSec2
                )
                elementsWithConstraints.append((
                    element,
                    RotationTargetConstraint(
                        rotationVelocity.maxValue,
                        rotationAcceleration,
                        rotationVelocity.minValue
                    )
                ))
            elif isinstance(element, EventTrigger):
                elementsWithConstraints.append((
                    element,
                    None
                ))
        
        return elementsWithConstraints
    
    def getPathElementsWithConstraintsNoWaypoints(
        self,
        defaults: DefaultGlobalConstraints | None = None,
        reportWarnings: bool = True
    ) -> list[tuple[PathElement, PathElementConstraint | None]]:
        """
        Gets all path elements with constraints, expanding waypoints into
        separate translation and rotation targets.
        
        This method is used by the path follower to get a flat list of targets without
        waypoint wrappers. Waypoints are split into their component translation and rotation
        targets with appropriate tRatios set.

        Args:
            defaults: Default global constraints to use.
                Defaults to None (resolve automatically).
            reportWarnings: Whether to log constraint warnings. Defaults to True.
        
        Returns:
            List of (PathElement, PathElementConstraint | None) pairs with waypoints expanded
        """
        
        if defaults is None:
            defaults = self._defaultState.constraints
        
        if self.elementValidationError() is not None:
            return []
        
        elementsWithConstraints: list[tuple[
            PathElement, PathElementConstraint | None
        ]] = self.getPathElementsWithConstraints(defaults, reportWarnings)
        out: list[tuple[PathElement, PathElementConstraint | None]] = []
        
        for i, (element, constraint) in enumerate(elementsWithConstraints):
            if isinstance(element, Waypoint):
                constraint = cast(WaypointConstraint, constraint)
                
                translationTarget: TranslationTarget = element.translationTarget
                translationTargetConstraint = TranslationTargetConstraint(
                    constraint.maxVelocityMetersPerSec,
                    constraint.maxAccelerationMetersPerSec2,
                    constraint.minVelocityMetersPerSec
                )
                rotationTarget: RotationTarget = element.rotationTarget
                rotationTargetConstraint = RotationTargetConstraint(
                    constraint.maxVelocityDegPerSec,
                    constraint.maxAccelerationDegPerSec2,
                    constraint.minVelocityDegPerSec
                )
                
                if i == 0 and self.hasAuthoredStart():
                    rotationTarget = RotationTarget(
                        rotationTarget.rotation,
                        0,
                        rotationTarget.profiledRotation
                    )
                    
                    out.append((translationTarget, translationTargetConstraint))
                    out.append((rotationTarget, rotationTargetConstraint))
                
                else:
                    rotationTarget = RotationTarget(
                        rotationTarget.rotation,
                        1,
                        rotationTarget.profiledRotation
                    )
                    
                    out.append((rotationTarget, rotationTargetConstraint))
                    out.append((translationTarget, translationTargetConstraint))
                
            else:
                out.append((element, constraint))
            
        return out
    
    def setFlipped(self, flipped: bool) -> Self:
        """
        Selects the desired alliance flip state. Repeating the same value has no effect.
        The transform is a half-turn around the field center; authored element order is preserved

        Args:
            flipped: whether to use the opposite alliance's coordinates
        Returns:
            this path
        """
        
        if self._flipped != flipped:
            self._transformElements(
                lambda t: Translation2d(
                    FlippingUtil.fieldSizeX - t.x, FlippingUtil.fieldSizeY - t.y
                ),
                lambda r: r - Rotation2d.fromDegrees(180)
            )
                
            self._flipped = flipped
        
        return self
    
    def setMirrored(self, mirrored: bool) -> Self:
        """
        Selects the desired reflection state across the field width.
        Repeating a value has no effect.

        Args:
            mirrored: whether to reflect Y and negate headings
        Returns:
            this path
        """
        
        if self._mirrored != mirrored:
            self._transformElements(
                lambda t: FlippingUtil.mirrorFieldPosition(t),
                lambda r: FlippingUtil.mirrorFieldRotation(r)
            )
                
            self._mirrored = mirrored
        
        return self
    
    def isFlipped(self) -> bool:
        """
        Returns:
            whether alliance flipping is currently applied
        """
        return self._flipped
    
    def isMirrored(self) -> bool:
        """
        Returns:
            whether field-width reflection is currently applied
        """
        return self._mirrored
    
    def _transformElements(
        self,
        position: Callable[[Translation2d], Translation2d],
        heading: Callable[[Rotation2d], Rotation2d]
    ):
        for i, element in enumerate(self._pathElements):
            if isinstance(element, TranslationTarget):
                self._pathElements[i] = TranslationTarget(
                    position(element.translation),
                    element.intermediateHandoffRadiusMeters,
                    element.handoffMode
                )
            
            elif isinstance(element, RotationTarget):
                self._pathElements[i] = RotationTarget(
                    heading(element.rotation),
                    element.tRatio,
                    element.profiledRotation
                )
            
            elif isinstance(element, Waypoint):
                self._pathElements[i] = Waypoint(
                    TranslationTarget(
                        position(element.translationTarget.translation),
                        element.translationTarget.intermediateHandoffRadiusMeters,
                        element.translationTarget.handoffMode
                    ),
                    RotationTarget(
                        heading(element.rotationTarget.rotation),
                        element.rotationTarget.tRatio,
                        element.rotationTarget.profiledRotation
                    )
                )
    
    
    def getAuthoredStartPose(
        self,
        fallbackRotation: Rotation2d | None = None
    ) -> Pose2d | None:
        """
        Returns the authored starting pose in this path's current flip/mirror
        state. Only a starting waypoint supplies an authored heading. A
        translation-only start uses `fallbackRotation` which defaults to zero
        heading if unset; a later rotation target is a destination, not a reset
        heading. Motion constraints are not checked by this geometry query.
        
        ```python
        start: Pose2d = path.getAuthoredStartPose()
        if start is not None:
            drive.resetPose(start)
        ```

        Args:
            fallbackRotation: heading to use for an authored translation-only
                start. Defaults to zero heading if None.
        Returns:
            the authored start, or empty for a current-pose start
        Raises:
            RuntimeError if the path's elements are invalid
        """
        if fallbackRotation is None:
            fallbackRotation = Rotation2d()
        
        if message := self.elementValidationError() is not None:
            raise RuntimeError(
                f"Cannot compute authored start: {message}"
            )
        if not self.hasAuthoredStart():
            return None
        
        first: PathElement = self._pathElements[0]
        if isinstance(first, Waypoint):
            return Pose2d(
                first.translationTarget.translation,
                first.rotationTarget.rotation
            )
        
        return Pose2d(
            cast(TranslationTarget, first).translation,
            fallbackRotation
        )
    
    def getStartPose(
        self,
        fallbackRotation: Rotation2d | None = None
    ) -> Pose2d:
        """
        Returns the authored starting pose, with a fallback heading for a
        translation-only start. Use `getAuthoredStartPose()` when a path may
        instead start from the measured pose.

        Args:
            fallbackRotation: heading to use for an authored translation-only
                start. Defaults to zero heading if None.
        Returns:
            the authored starting pose
        Raises:
            RuntimeError if the path's elements are invalid or no authored start
                exists
        """
        if fallbackRotation is None:
            fallbackRotation = Rotation2d()
        
        pose: Pose2d | None = self.getAuthoredStartPose(fallbackRotation)
        if pose is None:
            raise RuntimeError(
                "Path has no authored start;",
                "use getAuthoredStartPose() or the robot's measured pose"
            )
            
        return pose
    
    @overload
    def getInitialModuleDirection(self) -> Rotation2d: ...
    
    @overload
    def getInitialModuleDirection(
        self,
        fallbackRotation: Rotation2d,
        /
    ) -> Rotation2d: ...
    
    @overload
    def getInitialModuleDirection(
        self,
        poseSupplier: Callable[[], Pose2d],
        /
    ) -> Rotation2d: ...
    
    def getInitialModuleDirection(
        self,
        fallbackRotation_or_poseSupplier: (
            Rotation2d | Callable[[], Pose2d] | None
        ) = None
    ) -> Rotation2d:
        """
        Gets the initial direction the robot's modules should face when starting
        this path, using a custom pose supplier or a fallback rotation 
        (defaulting to 0 heading)
        
        This calculates the direction the swerve modules should face when
        beginning to follow the path, pointing toward the first translation
        target that is outside the robot's current handoff radius.
        
        **Recommendation:** It is highly recommended to pre-orient swerve modules
        toward this direction before the start of an autonomous routine (either
        via a command or by physically setting module orientations during robot
        setup). This prevents micro-deviations at the start of the autonomous
        routine caused by modules needing to rotate before driving.
        
        This optimization is primarily important for the autonomous phase where
        precise initial movement matters most. 

        Args:
            fallbackRotation_or_poseSupplier: Either a fallback rotation for
                computing the start pose (defaulting to 0 heading) or a callable
                that supplies the robot's current pose.

        Returns:
            The initial module direction, relative to the robot's rotation if
            the robot matches the path's authored start, or the supplied pose
            contains the robot's current rotation.
        """
        
        if fallbackRotation_or_poseSupplier is None:
            fallbackRotation_or_poseSupplier = Rotation2d()
        
        if isinstance(fallbackRotation_or_poseSupplier, Rotation2d):
            poseSupplier: Callable[[], Pose2d] = (
                lambda: self.getStartPose(fallbackRotation_or_poseSupplier)
            )
        else:
            poseSupplier = fallbackRotation_or_poseSupplier
        
        robotPose: Pose2d = poseSupplier()
        
        if self.elementValidationError() is not None:
            return Rotation2d()
        
        # Get all translation targets from the path
        pathElements: list[tuple[PathElement, PathElementConstraint | None]] = (
            self.getPathElementsWithConstraintsNoWaypoints()
        )
        translationTargets: list[TranslationTarget] = []
        
        for element, _ in pathElements:
            if isinstance(element, TranslationTarget):
                translationTargets.append(element)
        
        if not translationTargets:
            return Rotation2d()
        
        # if there is one translation target,
        # return direction of translation target from robot pose
        if len(translationTargets) == 1:
            target: Translation2d = translationTargets[0].translation
            target -= robotPose.translation()
            
            return robotPose.rotation() - Rotation2d(target.x, target.y)

        # if there is more than one translation target, choose the first target
        # whose handoff radius does not intersect robot pose and return
        # direction of that target from robot pose
        for itr in translationTargets:
            handoffRadius: float | None = itr.intermediateHandoffRadiusMeters
            if handoffRadius is None:
                handoffRadius = (
                    self.getDefaultGlobalConstraints()
                ).intermediateHandoffRadiusMeters
            
            distanceToTarget: float = robotPose.translation().distance(
                itr.translation
            )
            
            # if handoff radius exists and robot pose is outside the handoff
            # radius, use this target
            if distanceToTarget > handoffRadius:
                target = itr.translation
                target -= robotPose.translation()
                
                return robotPose.rotation() - Rotation2d(target.x, target.y)
            
        # if there is no target whose handoff radius does not intersect robot
        # pose, return direction of the last target from robot pose
        target = translationTargets[-1].translation
        target -= robotPose.translation()
        return robotPose.rotation() - Rotation2d(target.x, target.y)
    
    def copy(self) -> Self:
        """
        Creates a deep copy of this path.
        
        The copy includes all path elements, constraints, and preserves both
        transform states.

        Returns:
            A new Path with copied data
        """
        
        deepCopiedElements: list[PathElement] = []
        for element in self._pathElements:
            deepCopiedElements.append(element.copy())
        
        cls = type(self)
        newPath: Self = cls.__new__(cls)
        newPath._pathElements = deepCopiedElements
        newPath._pathConstraints = self._pathConstraints.copy()
        newPath._flipped = self._flipped
        newPath._mirrored = self._mirrored
        newPath._handoffMode = self._handoffMode
        newPath._tankDriveDirection = self._tankDriveDirection
        
        return newPath

# endregion
