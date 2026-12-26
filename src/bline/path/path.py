import math
import sys
from abc import ABC, abstractmethod
from collections.abc import Callable, Iterable
from dataclasses import dataclass, replace
from logging import Logger, getLogger
from pathlib import Path as FilePath
from typing import Final, Self, cast, overload

from wpimath import Pose2d, Rotation2d, Translation2d

from bline.field import FlippingUtil
from bline.path import (
    DriveDirection,
    HandoffMode,
    JsonPathCodec,
    PreparedPath,
    ProjectDefaults,
)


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
        """Creates a waypoint from a Pose2d, alongside an optional handoffRadius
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
        """Creates a copy of this translation target.
        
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
        """Creates a translation target from x, y coordinates, alongside an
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
    
    Uses a fluent API for easy configuration:
    ```python
    constraints: PathConstraints = (
        PathConstraints()
        .setMaxVelocityMetersPerSec(3.0)
        .setMaxAccelerationMetersPerSec2(2.0)
        .setEndTranslationToleranceMeters(0.05)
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
    
    
    # Extra helper method for the python inline overloads
    @staticmethod
    def _toRanges(
        value: float | RangedConstraint,
        *more: RangedConstraint
    ) -> tuple[RangedConstraint, ...]:
        
        if isinstance(value, (int, float)):
            if more:
                raise TypeError(
                    "Cannot pass additional RangedConstraints after a scalar float"
                )
            return (RangedConstraint(value, 0, sys.maxsize),)
        
        else:
            return (value, *more)


    @overload
    def setMaxVelocityMetersPerSec(self, value: float) -> Self: ...
    
    @overload
    def setMaxVelocityMetersPerSec(
        self,
        *constraints: RangedConstraint
    ) -> Self: ...
    
    def setMaxVelocityMetersPerSec(
        self,
        value: float | RangedConstraint,
        *more: RangedConstraint
    ) -> Self:
        """Sets the maximum translational velocity constraints.

        Args:
            value: Either a single float (applies to all elements) or a
                RangedConstraint for specific path element ranges.
            *more: Additional RangedConstraints if value is a RangedConstraint.
        Returns:
            This PathConstraints for chaining
        """
        self.maxVelocityMetersPerSec = self._toRanges(value, *more)
        return self
    
    
    @overload
    def setMaxAccelerationMetersPerSec2(self, value: float) -> Self: ...
    
    @overload
    def setMaxAccelerationMetersPerSec2(
        self,
        *constraints: RangedConstraint
    ) -> Self: ...
    
    def setMaxAccelerationMetersPerSec2(
        self,
        value: float | RangedConstraint,
        *more: RangedConstraint
    ) -> Self:
        """Sets the maximum translational acceleration constraints.

        Args:
            value: Either a single float (applies to all elements) or a
                RangedConstraint for specific path element ranges.
            *more: Additional RangedConstraints if value is a RangedConstraint.
        Returns:
            This PathConstraints for chaining
        """
        self.maxAccelerationMetersPerSec2 = self._toRanges(value, *more)
        return self
    
    
    @overload
    def setMaxVelocityDegPerSec(self, value: float) -> Self: ...
    
    @overload
    def setMaxVelocityDegPerSec(
        self,
        *constraints: RangedConstraint
    ) -> Self: ...

    def setMaxVelocityDegPerSec(
        self,
        value: float | RangedConstraint,
        *more: RangedConstraint
    ) -> Self:
        """Sets the maximum rotational velocity constraints.

        Args:
            value: Either a single float (applies to all elements) or a
                RangedConstraint for specific path element ranges.
            *more: Additional RangedConstraints if value is a RangedConstraint.
        Returns:
            This PathConstraints for chaining
        """
        self.maxVelocityDegPerSec = self._toRanges(value, *more)
        return self


    @overload
    def setMaxAccelerationDegPerSec2(self, value: float) -> Self: ...
    
    @overload
    def setMaxAccelerationDegPerSec2(
        self,
        *constraints: RangedConstraint
    ) -> Self: ...
    
    def setMaxAccelerationDegPerSec2(
        self,
        value: float | RangedConstraint,
        *more: RangedConstraint
    ) -> Self:
        """Sets the maximum rotational acceleration constraints.

        Args:
            value: Either a single float (applies to all elements) or a
                RangedConstraint for specific path element ranges.
            *more: Additional RangedConstraints if value is a RangedConstraint.
        Returns:
            This PathConstraints for chaining
        """
        self.maxAccelerationDegPerSec2 = self._toRanges(value, *more)
        return self
    
    
    @overload
    def setMinVelocityMetersPerSec(self, value: float) -> Self: ...
    
    @overload
    def setMinVelocityMetersPerSec(
        self,
        *constraints: RangedConstraint
    ) -> Self: ...
    
    def setMinVelocityMetersPerSec(
        self,
        value: float | RangedConstraint,
        *more: RangedConstraint
    ) -> Self:
        """
        Sets the minimum translational velocity constraints.
        
        This is an advanced feature. Minimum output baselines can help overcome
        static friction, but values that are too high may cause overshoot or
        controller oscillation near targets.

        Args:
            value: Either a single float (applies to all elements) or a
                RangedConstraint for specific path element ranges.
            *more: Additional RangedConstraints if value is a RangedConstraint.
        Returns:
            This PathConstraints for chaining
        """
        self.minVelocityMetersPerSec = self._toRanges(value, *more)
        return self


    @overload
    def setMinVelocityDegPerSec(self, value: float) -> Self: ...
    
    @overload
    def setMinVelocityDegPerSec(
        self,
        *constraints: RangedConstraint
    ) -> Self: ...

    def setMinVelocityDegPerSec(
        self,
        value: float | RangedConstraint,
        *more: RangedConstraint
    ) -> Self:
        """Sets the minimum rotational velocity constraints.
        
        This is an advanced feature. Minimum output baselines can help overcome
        static friction, but values that are too high may cause overshoot or
        controller oscillation near targets.

        Args:
            value: Either a single float (applies to all elements) or a
                RangedConstraint for specific path element ranges.
            *more: Additional RangedConstraints if value is a RangedConstraint.
        Returns:
            This PathConstraints for chaining
        """
        self.minVelocityDegPerSec = self._toRanges(value, *more)
        return self
    
    
    def setEndTranslationToleranceMeters(self, value: float) -> Self:
        """Sets the translation tolerance for path completion.

        Args:
            value: The tolerance in meters
        Returns:
            This PathConstraints for chaining
        """
        self.endTranslationToleranceMeters = value
        return self
    
    def setEndRotationToleranceDeg(self, value: float) -> Self:
        """Sets the rotation tolerance for path completion.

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
            PathConstraints()
            .setMaxVelocityMetersPerSec(1.5)
            .setMaxAccelerationMetersPerSec2(2.0)
        )
        transit: PathConstraints = (
            PathConstraints()
            .setMaxVelocityMetersPerSec(4.0)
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
    def combine(*constraints: "PathConstraints") -> "PathConstraints":
        """
        Combines constraint sets into a new object, preserving argument and range
        order. Inputs are not modified or retained as mutable lists.

        For each constraint type, the first matching range wins. Values are not
        added, averaged, or automatically reduced to the strictest limit. Put
        section overrides before a whole-path fallback:

        ```python
        slow: PathConstraints = PathConstraints().setMaxVelocityMetersPerSec(1.5)
        cruise: PathConstraints = PathConstraints().setMaxVelocityMetersPerSec(4.0)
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
        """Creates a copy of these constraints.

        Returns:
            A new PathConstraints with the same values
        """
        return replace(self)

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
        path: Path = Path(
            Waypoint(Pose2d(1, 1, Rotation2d.from_degrees(0))),
            TranslationTarget(2, 2),
            RotationTarget(Rotation2d.from_degrees(90), 0.5),
            Waypoint(Pose2d(3, 1, Rotation2d.from_degrees(180)))
        )

        # Load from JSON file
        path = Path("myPath")  # loads from deploy/autos/paths/myPath.json
    ```

    ## Alliance Flipping
    Paths can be flipped to the opposite alliance side using `flip()` and
    `undoFlip()`. This uses `FlippingUtil` to transform coordinates.
    """
    
    _logger: Final[Logger] = getLogger(__name__)
    
    _pathElements: list[PathElement]
    _pathConstraints: PathConstraints
    # The numerical defaults are not loaded lazily, or else the dataclass
    # requires DefaultGlobalConstraints | None, causing casting issues
    # for all functions that need the constraints down the line.
    # Logic remains the same (load from json, else load from backup)
    @dataclass(frozen=True)
    class _DefaultState:
        constraints: DefaultGlobalConstraints
        handoffMode: HandoffMode
    
    _defaultState: _DefaultState = _DefaultState(
        JsonPathCodec.loadProjectDefaults(
            JsonPathCodec.projectRoot()
        ).constraints,
        HandoffMode.RADIUS
    )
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
        if mode is None:
            raise TypeError("Default handoff mode cannot be None")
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
        if direction is None:
            raise TypeError("Tank drive direction cannot be None")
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
        """Overrides the default handoff mode for this path.
        Args:
            mode: the new handoff mode
        Returns:
            this path
        """
        self._handoffMode = mode
        return self
    
    def clearHandoffMode(self) -> Self:
        """Inherits the project default handoff mode
        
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
        """Creates a new Path with the specified elements, along with 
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
        if pathElements is None:
            raise TypeError("pathElements cannot be None")
        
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
        """Loads a Path from a JSON file in the default project root directory.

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
        if defaults is None:
            raise TypeError("Project defaults cannot be None")
        cls._defaultState = cls._DefaultState(
            defaults.constraints, defaults.handoffMode
        )
    
    @classmethod
    def currentProjectDefaults(cls) -> ProjectDefaults:
        state: Path._DefaultState = cls._defaultState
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
                or translation.intermediateHandoffRadiusMeters is None
                or translation.handoffMode is None
                or not math.isfinite(translation.intermediateHandoffRadiusMeters)
                or translation.intermediateHandoffRadiusMeters < 0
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
    
    def getDefaultGlobalConstraints(self) -> DefaultGlobalConstraints:
        """Gets a copy of the current default global constraints.

        Returns:
            A copy of the default global constraints
        """
        return self._defaultState.constraints.copy()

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
        if defaultGlobalConstraints is None:
            raise TypeError("defaultGlobalConstraints cannot be None")
        
        cls._defaultState = cls._DefaultState(
            defaultGlobalConstraints.copy(),
            cls.getDefaultHandoffMode()
        )
    
    def getPathConstraints(self) -> PathConstraints:
        """Gets a copy of this path's constraints.

        Returns:
            A copy of the path constraints
        """
        return self._pathConstraints.copy()

    def setPathConstraints(self, pathConstraints: PathConstraints) -> None:
        """Sets this path's constraints.

        Args:
            pathConstraints: The new path constraints
        
        Raises:
            TypeError: if pathConstraints is None
        """
        if pathConstraints is None:
            raise TypeError("pathConstraints cannot be None")
        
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
            or self._defaultState.constraints.endTranslationToleranceMeters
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
            or self._defaultState.constraints.endRotationToleranceDeg
        )
    
    def addPathElement(self, pathElement: PathElement) -> Self:
        """Adds a path element to the end of this path.

        Args:
            pathElement: The element to add

        Returns:
            This path for chaining
        """
        self._pathElements.append(pathElement)
        return self

    def getElement(self, index: int) -> PathElement:
        """Gets a path element by index.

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
        """Sets a path element at the specified index.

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
        """Removes and returns a path element at the specified index.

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
        """Reorders the path elements according to the specified order.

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
        """Gets a copy of all path elements.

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
        """Sets the path elements, replacing all existing elements.

        Args:
            pathElements: The new list of path elements
        
        Raises:
            TypeError: if pathElements is None
        """
        if pathElements is None:
            raise TypeError("pathElements cannot be None")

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
                    f"Path constraint conflict for {label} at ordinal {ordinal}:",
                    f"minimum {minValue} exceeds maximum {maxValue}; using global",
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
            defaultGlobalConstraints = self._defaultState.constraints
        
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
                    
                    out.append((translationTarget, translationTargetConstraint))
                    out.append((rotationTarget, rotationTargetConstraint))
                
            else:
                out.append((element, constraint))
            
        return out
    
    def setFlipped(self, flipped: bool) -> Self:
        """Selects the desired alliance flip state. Repeating the same value has no effect.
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
                lambda r: Rotation2d(r.radians() - math.pi)
            )
                
            self.flipped = flipped
        
        return self
    
    def setMirrored(self, mirrored: bool) -> Self:
        """Selects the desired reflection state across the field width.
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
                
            self.mirrored = mirrored
        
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
            
            distanceToTarget: float = robotPose.getTranslation.distance(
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
