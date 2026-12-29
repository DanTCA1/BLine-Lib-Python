
import sys
from abc import ABC, abstractmethod
from collections.abc import Iterable
from dataclasses import dataclass, replace
from typing import Self

from wpimath import Pose2d, Rotation2d, Translation2d

from bline.path import HandoffMode

# region Abstracts

class PathElement(ABC):
    """
    Abstract base class for all path element types.
    
    Path elements define the targets that make up a path. The three
    permitted implementations are:
    - `Waypoint` - Combined translation and rotation target
    - `TranslationTarget` - Position target only
    - `RotationTarget` - Holonomic rotation target only
    """
    
    @abstractmethod
    def copy(self) -> "PathElement":
        """Creates a deep copy of this path element.

        Returns:
            A new PathElement with the same values
        """
class PathElementConstraint(ABC):
    """
    Abstract base class for constraints associated with path elements.
    
    Each path element type has a corresponding constraint type that defines
    the velocity and acceleration limits for that element.
    
    The three permitted implementations are:
    - `WaypointConstraint` - Constraints for a `Waypoint` element
    - `TranslationTargetConstraint` - Constraints for a `TranslationTarget` element
    - `RotationTargetConstraint` - Constraints for a  `RotationTarget` element
    """

# endregion
# region Elem Constr

@dataclass(frozen=True)
class WaypointConstraint(PathElementConstraint):
    """
    Constraints for a `Waypoint`, including both translation and rotation limits.
    
    Attributes:
        maxVelocityMetersPerSec: Maximum translational velocity in meters per second
        maxAccelerationMetersPerSec2: Maximum translational acceleration in meters
            per second squared
        maxVelocityDegPerSec: Maximum rotational velocity in degrees per second
        maxAccelerationDegPerSec2: Maximum rotational acceleration in degrees per
            second squared
        minVelocityMetersPerSec: Minimum translational velocity baseline in meters
            per second
        minVelocityDegPerSec: Minimum rotational velocity baseline in degrees per
            second
    """
    
    maxVelocityMetersPerSec: float
    maxAccelerationMetersPerSec2: float
    maxVelocityDegPerSec: float
    maxAccelerationDegPerSec2: float
    minVelocityMetersPerSec: float = 0.0
    minVelocityDegPerSec: float = 0.0

@dataclass(frozen=True)
class TranslationTargetConstraint(PathElementConstraint):
    """
    Constraints for a `TranslationTarget`.
    
    Attributes:
        maxVelocityMetersPerSec: Maximum translational velocity in meters per second
        maxAccelerationMetersPerSec2: Maximum translational acceleration in meters 
            per second squared
        minVelocityMetersPerSec: Minimum translational velocity baseline in meters 
            per second
    """
    
    maxVelocityMetersPerSec: float
    maxAccelerationMetersPerSec2: float
    minVelocityMetersPerSec: float = 0.0

@dataclass(frozen=True)
class RotationTargetConstraint(PathElementConstraint):
    """
    Constraints for a `RotationTarget`.
    
    Attributes:
        maxVelocityDegPerSec: Maximum rotational velocity in degrees per second
        maxAccelerationDegPerSec2: Maximum rotational acceleration in degrees per
            second squared
        minVelocityDegPerSec: Minimum rotational velocity baseline in degrees per
            second
    """
    
    maxVelocityDegPerSec: float
    maxAccelerationDegPerSec2: float
    minVelocityDegPerSec: float = 0.0

# endregion
# region Path Elements

@dataclass(frozen=True)
class Waypoint(PathElement):
    """
    A waypoint that combines both a translation target and a rotation target.
    
    Waypoints are the most common path element type, defining both where the 
    robot should be and what holonomic rotation it should have at that location.
    The rotation target within a waypoint has its tRatio automatically set based
    on position in the path.
    
    Multiple constructors are provided for convenience:
    ```python
    # From Pose2d
    Waypoint.fromPose(Pose2d(1, 2, Rotation2d.from_degrees(90)))
    
    # With custom handoff radius
    Waypoint.fromPose(Pose2d(1, 2, Rotation2d.from_degrees(90)), handoffRadius=0.3)
    
    # From individual components
    Waypoint.fromTranslation(Translation2d(1, 2), Rotation2d.from_degrees(90))
    
    # With profiled rotation disabled
    Waypoint.fromPose(pose, profiledRotation=False)
    ```
    
    Attributes:
        translationTarget: The position target for this waypoint
        rotationTarget: The holonomic rotation target for this waypoint
    """
    
    translationTarget: "TranslationTarget"
    rotationTarget: "RotationTarget"
    
    def withHandoffMode(self, mode: HandoffMode) -> Self:
        """
        Args:
            mode: The handoff mode to apply to the translation target
        Returns:
            A copy with the specified handoff mode
        """
        return replace(
            self,
            translationTarget = self.translationTarget.withHandoffMode(mode),
        )
    
    def withoutHandoffMode(self) -> Self:
        """
        Returns:
            A copy inheriting the path/project handoff mode
        """
        return replace(
            self,
            translationTarget = self.translationTarget.withoutHandoffMode()
        )
    
    def withHandoffDistanceMeters(self, distance: float) -> Self:
        """
        Args:
            distance: The handoff distance to apply to the translation target
        Returns:
            A copy with the specified intermediate handoff distance in meters
        """
        return replace(
            self,
            translationTarget = (
                self.translationTarget.withHandoffDistanceMeters(distance)
            )

        )
    
    def copy(self) -> Self:
        """
        Returns:
            A new waypoint with copied translation and rotation targets
        """
        return type(self)(
            self.translationTarget.copy(),
            self.rotationTarget.copy()
        )
    
    
    @classmethod
    def fromTranslation(
        cls,
        translation: Translation2d,
        rotation: Rotation2d,
        handoffRadius: float | None = None,
        profiledRotation: bool = True
    ) -> Self:
        """
        Creates a waypoint from a translation and rotation, alongside an optional
        handoffRadius and profiled rotation control.

        Args:
            translation: The target position
            rotation: The target holonomic rotation
            handoffRadius: The intermediate handoff radius in meters.
                Defaults to None (using the global default).
            profiledRotation: Whether to interpolate rotation along the path
                segment. Defaults to True.
        """
        return cls(
            TranslationTarget(translation, handoffRadius),
            RotationTarget(rotation, 1.0, profiledRotation)
        )
    
    @classmethod
    def fromPose(
        cls,
        pose: Pose2d,
        handoffRadius: float | None = None,
        profiledRotation: bool = True
    ) -> Self:
        """
        Creates a waypoint from a Pose2d, alongside an optional handoffRadius
        and profiled rotation control.

        Args:
            pose: The pose containing position and rotation.
            handoffRadius: The intermediate handoff radius in meters.
                Defaults to None (using the global default).
            profiledRotation: Whether to interpolate rotation along the path
                segment. Defaults to True.
        """
        return cls.fromTranslation(
            pose.translation(),
            pose.rotation(),
            handoffRadius,
            profiledRotation
        )
    
    @classmethod
    def fromXY(
        cls,
        x: float,
        y: float,
        rotation: Rotation2d,
        handoffRadius: float | None = None,
        profiledRotation: bool = True
    ) -> Self:
        """Creates a waypoint from x, y coordinates and a rotation, alongside an
        optional handoffRadius and profiled rotation control.

        Args:
            x: The x coordinate in meters
            y: The y coordinate in meters
            rotation: The target holonomic rotation
            handoffRadius: The intermediate handoff radius in meters.
                Defaults to None (using the global default).
            profiledRotation: Whether to interpolate rotation along the path
                segment. Defaults to True.
        """
        return cls.fromTranslation(
            Translation2d(x, y),
            rotation,
            handoffRadius,
            profiledRotation
        )

@dataclass(frozen=True)
class TranslationTarget(PathElement):
    """
    A translation target defining a position the robot should drive through.
    
    Translation targets form the "backbone" of a path. The robot will drive
    through each translation target in sequence. An optional intermediate handoff
    radius determines when the path follower switches to the next target.
    
    Attributes:
        translation: The target position in field coordinates
        intermediateHandoffRadiusMeters: Optional radius at which to switch to 
            the next target. If empty, the global default is used.
        handoffMode: Optional handoff mode to apply to this translation target.
            If empty, the path/project default is used.
    """
    
    translation: Translation2d
    intermediateHandoffRadiusMeters: float | None = None
    handoffMode: HandoffMode | None = None
    
    def __post_init__(self) -> None:
        if self.translation is None:
            raise ValueError("Translation cannot be None")
    
    def withHandoffMode(self, mode: HandoffMode) -> Self:
        """
        Args:
            mode: The handoff mode to apply to this translation target
        Returns:
            A copy with the specified handoff mode
        """
        return replace(self, handoffMode=mode)
    
    def withoutHandoffMode(self) -> Self:
        """
        Returns:
            A copy inheriting its handoff mode from path/project defaults
        """
        return replace(self, handoffMode=None)
    
    def withHandoffDistanceMeters(self, distance: float) -> Self:
        """
        Args:
            distance: The handoff distance to apply to this translation target
        Returns:
            A copy with the specified intermediate handoff distance in meters
        """
        return replace(self, intermediateHandoffRadiusMeters=distance)
    
    def copy(self) -> Self:
        """
        Creates a copy of this translation target.
        
        Returns:
            A new translation target with copied values
        """
        return replace(self)
    
    @classmethod
    def fromXY(
        cls,
        x: float,
        y: float,
        handoffRadius: float | None = None,
        handoffMode: HandoffMode | None = None
    ):
        """
        Creates a translation target from x, y coordinates, alongside an
        optional handoffRadius and handoffMode.

        Args:
            x: The x coordinate in meters
            y: The y coordinate in meters
            handoffRadius: The intermediate handoff radius in meters. 
                Defaults to None (using the global default).
            handoffMode: The handoff mode to apply. Defaults to None
                (inheriting from path/project defaults).
        """
        return cls(
            translation=Translation2d(x, y),
            intermediateHandoffRadiusMeters=handoffRadius,
            handoffMode=handoffMode
        )

@dataclass(frozen=True)
class RotationTarget(PathElement):
    """
    A rotation target defining a holonomic rotation the robot should achieve.
    
    Rotation targets can be placed between translation targets and use a tRatio
    to specify where along the segment the rotation should be achieved. A tRatio
    of 0 means at the start of the segment, 1 means at the end.
    
    When `profiledRotation` is true, the rotation is interpolated smoothly
    from the previous rotation to this target based on progress along the segment.
    When false, the robot immediately targets this rotation.
    
    Attributes:
        rotation: The target holonomic rotation
        tRatio: The position along the segment (0-1) where this rotation should
            be achieved
        profiledRotation: Whether to interpolate the rotation based on position.
            Defaults to True.
    """
    
    rotation: Rotation2d
    tRatio: float
    profiledRotation: bool = True
    
    def copy(self) -> Self:
        """Creates a copy of this rotation target

        Returns:
            A new RotationTarget with the same values
        """
        return replace(self)

@dataclass(frozen=True)
class EventTrigger(PathElement):
    """
    An event trigger that fires a user-registered action at a tRatio along a segment.

    Event triggers are placed between translation targets and use their tRatio to
    determine when the action should fire along the segment.

    Attributes:
        tRatio: The position along the segment (0-1) where this event should trigger
        libKey: The key used to look up the registered action
    """
    
    tRatio: float
    libKey: str
    
    def copy(self) -> Self:
        """Creates a copy of this event trigger

        Returns:
            A new EventTrigger with the same values
        """
        return replace(self)

# endregion
# region Path Constr

@dataclass(frozen=True)
class RangedConstraint:
    """
    A constraint value that applies to a range of path elements.
    
    Ranged constraints allow different velocity/acceleration limits for different
    sections of a path. The constraint applies to elements with ordinals between
    startOrdinal and endOrdinal (inclusive).
    
    Attributes:
        value: The constraint value (velocity or acceleration)
        startOrdinal: The first element ordinal this constraint applies to
        endOrdinal: The last element ordinal this constraint applies to
    """
    
    value: float
    startOrdinal: int
    endOrdinal: int

# This is a class in the java version, but doesn't have any functionality that
# stops it from just being a record (dataclass), so it's a dataclass here.
@dataclass(frozen=True)
class DefaultGlobalConstraints:
    """
    Default global constraints that apply when path-specific constraints are not
    set.
    
    These constraints are loaded from a config.json file or can be set
    programmatically. They provide fallback values for all constraint types when
    individual paths don't specify their own limits.
    
    Attributes:
        maxVelocityMetersPerSec: Default maximum translational velocity (m/s)
        maxAccelerationMetersPerSec2: Default maximum translational acceleration
            (m/s²)
        maxVelocityDegPerSec: Default maximum rotational velocity (deg/s)
        maxAccelerationDegPerSec2: Default maximum rotational acceleration
            (deg/s²)
        endTranslationToleranceMeters: Tolerance for reaching final position (m)
        endRotationToleranceDeg: Tolerance for reaching final holonomic rotation
            (deg)
        intermediateHandoffRadiusMeters: Default radius for switching between
            targets (m)
    """
    
    maxVelocityMetersPerSec: float
    maxAccelerationMetersPerSec2: float
    maxVelocityDegPerSec: float
    maxAccelerationDegPerSec2: float
    endTranslationToleranceMeters: float
    endRotationToleranceDeg: float
    intermediateHandoffRadiusMeters: float
    
    def copy(self) -> Self:
        """Creates a copy of these constraints.

        Returns:
            A new DefaultGlobalConstraints with the same values
        """
        return replace(self)

# Compared to java records, python dataclasses can be mutable, allowing this
# to be a dataclass instead of a normal class like in the java version.
@dataclass
class PathConstraints:
    """
    Path-specific constraints that override global defaults.
    
    This class allows setting velocity and acceleration limits that apply only
    to a specific path. Constraints can be set as single values (applying to the
    entire path) or as ranged constraints (applying to specific sections).
    
    Supports both a fluent (method-chaining) and keyword-argument API:
    ```python
    # Fluent style
    constraints: PathConstraints = (
        PathConstraints()
        .setMaxVelocityMetersPerSec(3.0)
        .setMaxAccelerationMetersPerSec2(2.0)
        .setEndTranslationToleranceMeters(0.05)
    )
    
    # Keyword-argument style
    constraints: PathConstraints = PathConstraints(
        maxVelocityMetersPerSec=3.0,
        maxAccelerationMetersPerSec2=2.0,
        endTranslationToleranceMeters=0.05
    )
    ```
    """
    
    maxVelocityMetersPerSec: tuple[RangedConstraint, ...] | None = None
    maxAccelerationMetersPerSec2: tuple[RangedConstraint, ...] | None = None
    maxVelocityDegPerSec: tuple[RangedConstraint, ...] | None = None
    maxAccelerationDegPerSec2: tuple[RangedConstraint, ...] | None = None
    minVelocityMetersPerSec: tuple[RangedConstraint, ...] | None = None
    minVelocityDegPerSec: tuple[RangedConstraint, ...] | None = None
    endTranslationToleranceMeters: float | None = None
    endRotationToleranceDeg: float | None = None
    
    def __init__(
        self,
        maxVelocityMetersPerSec: float | Iterable[RangedConstraint] | None = None,
        maxAccelerationMetersPerSec2: float | Iterable[RangedConstraint] | None = None,
        maxVelocityDegPerSec: float | Iterable[RangedConstraint] | None = None,
        maxAccelerationDegPerSec2: float | Iterable[RangedConstraint] | None = None,
        minVelocityMetersPerSec: float | Iterable[RangedConstraint] | None = None,
        minVelocityDegPerSec: float | Iterable[RangedConstraint] | None = None,
        endTranslationToleranceMeters: float | None = None,
        endRotationToleranceDeg: float | None = None
    ) -> None:
        self.maxVelocityMetersPerSec = self._toRanges(maxVelocityMetersPerSec)
        self.maxAccelerationMetersPerSec2 = self._toRanges(maxAccelerationMetersPerSec2)
        self.maxVelocityDegPerSec = self._toRanges(maxVelocityDegPerSec)
        self.maxAccelerationDegPerSec2 = self._toRanges(maxAccelerationDegPerSec2)
        self.minVelocityMetersPerSec = self._toRanges(minVelocityMetersPerSec)
        self.minVelocityDegPerSec = self._toRanges(minVelocityDegPerSec)
        self.endTranslationToleranceMeters = endTranslationToleranceMeters
        self.endRotationToleranceDeg = endRotationToleranceDeg

    # Extra helper method for the python inline overloads
    @staticmethod
    def _toRanges(
        value: float | Iterable[RangedConstraint] | None
    ) -> tuple[RangedConstraint, ...] | None:
        
        if isinstance(value, (int, float)):
            return (RangedConstraint(value, 0, sys.maxsize),)
        
        if value is None:
            return None
        
        else:
            return tuple(value)

    def setMaxVelocityMetersPerSec(
        self,
        value: float | Iterable[RangedConstraint] | None
    ) -> Self:
        """Sets the maximum translational velocity constraints.

        Args:
            value: Either a single float (applies to all elements) or an
                iterable of RangedConstraint for specific path element ranges.
        Returns:
            This PathConstraints for chaining
        """
        self.maxVelocityMetersPerSec = self._toRanges(value)
        return self
    
    
    def setMaxAccelerationMetersPerSec2(
        self,
        value: float | Iterable[RangedConstraint] | None
    ) -> Self:
        """
        Sets the maximum translational acceleration constraints.

        Args:
            value: Either a single float (applies to all elements) or an
                iterable of RangedConstraint for specific path element ranges.
        Returns:
            This PathConstraints for chaining
        """
        self.maxAccelerationMetersPerSec2 = self._toRanges(value)
        return self
    
    
    def setMaxVelocityDegPerSec(
        self,
        value: float | Iterable[RangedConstraint] | None
    ) -> Self:
        """
        Sets the maximum rotational velocity constraints.

        Args:
            value: Either a single float (applies to all elements) or an
                iterable of RangedConstraint for specific path element ranges.
        Returns:
            This PathConstraints for chaining
        """
        self.maxVelocityDegPerSec = self._toRanges(value)
        return self


    def setMaxAccelerationDegPerSec2(
        self,
        value: float | Iterable[RangedConstraint] | None
    ) -> Self:
        """
        Sets the maximum rotational acceleration constraints.

        Args:
            value: Either a single float (applies to all elements) or an
                iterable of RangedConstraint for specific path element ranges.
        Returns:
            This PathConstraints for chaining
        """
        self.maxAccelerationDegPerSec2 = self._toRanges(value)
        return self
    

    def setMinVelocityMetersPerSec(
        self,
        value: float | Iterable[RangedConstraint] | None
    ) -> Self:
        """
        Sets the minimum translational velocity constraints.
        
        This is an advanced feature. Minimum output baselines can help overcome
        static friction, but values that are too high may cause overshoot or
        controller oscillation near targets.

        Args:
            value: Either a single float (applies to all elements) or an
                iterable of RangedConstraint for specific path element ranges.
        Returns:
            This PathConstraints for chaining
        """
        self.minVelocityMetersPerSec = self._toRanges(value)
        return self


    def setMinVelocityDegPerSec(
        self,
        value: float | Iterable[RangedConstraint] | None
    ) -> Self:
        """
        Sets the minimum rotational velocity constraints.
        
        This is an advanced feature. Minimum output baselines can help overcome
        static friction, but values that are too high may cause overshoot or
        controller oscillation near targets.

        Args:
            value: Either a single float (applies to all elements) or an
                iterable of RangedConstraint for specific path element ranges.
        Returns:
            This PathConstraints for chaining
        """
        self.minVelocityDegPerSec = self._toRanges(value)
        return self
    
    
    def setEndTranslationToleranceMeters(self, value: float | None) -> Self:
        """
        Sets the translation tolerance for path completion.

        Args:
            value: The tolerance in meters
        Returns:
            This PathConstraints for chaining
        """
        self.endTranslationToleranceMeters = value
        return self
    
    def setEndRotationToleranceDeg(self, value: float | None) -> Self:
        """
        Sets the rotation tolerance for path completion.

        Args:
            value: The tolerance in degrees
        Returns:
            This PathConstraints for chaining
        """
        self.endRotationToleranceDeg = value
        return self
    
    
    def inRange(self, startOrdinal: int, endOrdinal: int) -> Self:
        """
        Copies these constraints, restricting their velocity and acceleration
        ranges to the inclusive interval `startOrdinal..endOrdinal`. This is
        useful for applying a reusable preset to different sections of different
        paths:

        ```python
        intake: PathConstraints = (
            PathConstraints(
                maxVelocityMetersPerSec=1.5,
                maxAccelerationMetersPerSec2=2.0
            )
        )
        transit: PathConstraints = (
            PathConstraints(
                maxVelocityMetersPerSec=4.0
            )
        )
        path.setPathConstraints(
            PathConstraints.combine(
                intake.inRange(1, 3),
                transit.inRange(4, 6)
            )
        )
        # Translation ordinals 1-3 use intake's speed and acceleration.
        # Ordinals 4-6 use transit's speed and the default acceleration.
        # Ordinal 0 uses the project defaults. Neither preset was changed.
        ```
        
        Ordinals start at zero. Translational limits count translation targets
        and waypoints; rotational limits count rotation targets and waypoints.
        Events count toward neither. The same interval is applied independently
        to those two ordinal sequences, not to raw element indices. A 
        measured/ghost start is not an authored element and adds no ordinal.

        Existing ranges are intersected, not shifted: a range of 1-4 restricted
        to 3-6 becomes 3-4. Disjoint ranges are removed; unset properties remain
        unset. End tolerances are copied unchanged and remain path-wide, even if
        no velocity/acceleration range intersects.

        Args:
            startOrdinal: first included ordinal (nonnegative)
            endOrdinal: last included ordinal, at least startOrdinal
        Returns:
            an independent constraint set; this object is unchanged
        Raises:
            ValueError if the requested interval is negative or reversed"""
        
        if startOrdinal < 0 or endOrdinal < startOrdinal:
            raise ValueError(
                "Constraint range requires 0 <= startOrdinal <= endOrdinal"
            )
            
        result: PathConstraints = self.copy()
        result.maxVelocityMetersPerSec = self._intersect(
            self.maxVelocityMetersPerSec, startOrdinal, endOrdinal
        )
        result.maxAccelerationMetersPerSec2 = self._intersect(
            self.maxAccelerationMetersPerSec2, startOrdinal, endOrdinal
        )
        result.maxVelocityDegPerSec = self._intersect(
            self.maxVelocityDegPerSec, startOrdinal, endOrdinal
        )
        result.maxAccelerationDegPerSec2 = self._intersect(
            self.maxAccelerationDegPerSec2, startOrdinal, endOrdinal
        )
        result.minVelocityMetersPerSec = self._intersect(
            self.minVelocityMetersPerSec, startOrdinal, endOrdinal
        )
        result.minVelocityDegPerSec = self._intersect(
            self.minVelocityDegPerSec, startOrdinal, endOrdinal
        )
        return result
    
    @staticmethod
    def combine(constraints: Iterable["PathConstraints"]) -> "PathConstraints":
        """
        Combines constraint sets into a new object, preserving argument and range
        order. Inputs are not modified or retained as mutable lists.

        For each constraint type, the first matching range wins. Values are not
        added, averaged, or automatically reduced to the strictest limit. Put
        section overrides before a whole-path fallback:

        ```python
        slow: PathConstraints = PathConstraints(maxVelocityMetersPerSec=1.5)
        cruise: PathConstraints = PathConstraints(maxVelocityMetersPerSec=4.0)
        limits: PathConstraints = PathConstraints.combine(slow.inRange(1, 3), cruise)
        # Speed is 1.5 m/s at ordinals 1-3 and 4.0 m/s elsewhere.
        # Reversing the arguments would make cruise win everywhere.
        ```

        Maximum/minimum translation and angular speeds, and both accelerations,
        are combined independently. Each end tolerance uses the first explicitly
        supplied value and remains path-wide. With no matching range or explicit
        tolerance, normal project defaults apply. Subsequent edits to an input do
        not update an already combined result; combine again and call 
        `Path.setPathConstraints(PathConstraints)` to apply changed presets.

        Args:
            constraints: constraint sets in precedence order (no None entries)
        Returns:
            independent combined constraints, or empty constraints for no arguments
        Raises:
            TypeError if the array or an entry is None
        """
        
        if not constraints:
            raise TypeError("At least one PathConstraints must be provided")
        
        result: PathConstraints = PathConstraints()
        for source in constraints:
            if source is None:
                raise TypeError("Constraint sets cannot be None")
            
            result.maxVelocityMetersPerSec = PathConstraints._append(
                result.maxVelocityMetersPerSec,
                source.maxVelocityMetersPerSec
            )
            result.maxAccelerationMetersPerSec2 = PathConstraints._append(
                result.maxAccelerationMetersPerSec2,
                source.maxAccelerationMetersPerSec2
            )
            result.maxVelocityDegPerSec = PathConstraints._append(
                result.maxVelocityDegPerSec,
                source.maxVelocityDegPerSec
            )
            result.maxAccelerationDegPerSec2 = PathConstraints._append(
                result.maxAccelerationDegPerSec2,
                source.maxAccelerationDegPerSec2
            )
            result.minVelocityMetersPerSec = PathConstraints._append(
                result.minVelocityMetersPerSec,
                source.minVelocityMetersPerSec
            )
            result.minVelocityDegPerSec = PathConstraints._append(
                result.minVelocityDegPerSec,
                source.minVelocityDegPerSec
            )
            if result.endTranslationToleranceMeters is None:
                result.endTranslationToleranceMeters = (
                    source.endTranslationToleranceMeters
                )
            if result.endRotationToleranceDeg is None:
                result.endRotationToleranceDeg = (
                    source.endRotationToleranceDeg
                )
        
        return result
    
    @staticmethod
    def _intersect(
        ranges: tuple[RangedConstraint, ...] | None,
        start: int,
        end: int
    ) -> tuple[RangedConstraint, ...] | None:
        if ranges is None:
            return None
        
        return tuple(
            RangedConstraint(r.value, low, high)
            for r in ranges
            if (
                (low := max(start, r.startOrdinal))
                <= (high := min(end, r.endOrdinal))
            )
        )
        
    @staticmethod
    def _append(
        first: tuple[RangedConstraint, ...] | None,
        second: tuple[RangedConstraint, ...] | None
    ) -> tuple[RangedConstraint, ...] | None:
        if first is None and second is None:
            return None
        
        return (first or ()) + (second or ())
    
    def copy(self) -> Self:
        """
        Creates a copy of these constraints.

        Returns:
            A new PathConstraints with the same values
        """
        return replace(self)

# endregion
