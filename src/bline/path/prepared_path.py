import math
from abc import ABC
from dataclasses import dataclass
from typing import Self, cast

from wpimath import Pose2d, Rotation2d, Translation2d

from bline.path import (
    DefaultGlobalConstraints,
    DriveDirection,
    HandoffMode,
    Path,
    PathElement,
    PathElementConstraint,
    ProjectDefaults,
    RotationTargetConstraint,
    TranslationTarget,
    TranslationTargetConstraint,
    Waypoint,
)


@dataclass(frozen=True)
class PreparedPath:
    """
    Immutable execution data shared by the path loader and follower.
    Internal library bridge, not an application configuration API. Use `Path`
    and the command builders.
    """
    
    authoredStart: "AuthoredStart | None"
    direction: DriveDirection
    elements: list[tuple[PathElement, "MotionConstraint | None"]]
    defaults: "Defaults"
    handoffMode: HandoffMode
    translationTolerance: float
    rotationToleranceDegrees: float
    rollingEnd: bool
    tankFinalHeading: float | None
    
    def __post_init__(self) -> None:
        self.elements = self.elements.copy()
        
    @dataclass(frozen=True)
    class AuthoredStart:
        translation: Translation2d
        rotation: Rotation2d | None
        
        def pose(self, measuredHeading: Rotation2d) -> Pose2d:
            return Pose2d(self.translation, self.rotation or measuredHeading)
        
    @dataclass(frozen=True)
    class Defaults:
        maxVelocityMetersPerSec: float
        maxAccelerationMetersPerSec2: float
        maxVelocityDegPerSec: float
        maxAccelerationDegPerSec2: float
    
    class MotionConstraint(ABC): ...
    
    @dataclass(frozen=True)
    class TranslationLimits(MotionConstraint):
        maxVelocityMetersPerSec: float
        maxAccelerationMetersPerSec2: float
        minVelocityMetersPerSec: float
    
    @dataclass(frozen=True)
    class RotationLimits(MotionConstraint):
        maxVelocityDegPerSec: float
        maxAccelerationDegPerSec2: float
        minVelocityDegPerSec: float = 0.0
        
    @classmethod
    def validationError(cls, source: Path) -> str | None:
        try:
            cls.create(source, None, None, False)
            return None
        except ValueError as e:
            return str(e)
    
    @classmethod
    def create(
        cls,
        source: Path,
        flipped: bool | None,
        mirrored: bool | None,
        reportWarnings: bool = True
    ) -> Self:
        if e := source.elementValidationError() is not None:
            raise ValueError(e)
        
        path: Path = source.copy()
        if flipped is not None:
            path.flipped = flipped
        if mirrored is not None:
            path.mirrored = mirrored
        
        settings: ProjectDefaults = Path.currentProjectDefaults()
        defaults: DefaultGlobalConstraints = settings.constraints()
        
        cls._positive(
            defaults.maxVelocityMetersPerSec, "Default maximum translation velocity"
        )
        cls._positive(
            defaults.maxAccelerationMetersPerSec2, "Default translation acceleration"
        )
        cls._positive(
            defaults.maxVelocityDegPerSec, "Default maximum angular velocity"
        )
        cls._positive(
            defaults.maxAccelerationDegPerSec2, "Default angular acceleration"
        )
        cls._nonnegative(
            defaults.intermediateHandoffRadiusMeters, "Default handoff distance"
        )
        
        translationTolerance: float | None = (
            path.getPathConstraints().endTranslationToleranceMeters
        )
        if translationTolerance is None:
            translationTolerance = defaults.endTranslationToleranceMeters
            
        rotationTolerance: float | None = (
            path.getPathConstraints().endRotationToleranceDeg
        )
        if rotationTolerance is None:
            rotationTolerance = defaults.endRotationToleranceDeg
        
        cls._positive(translationTolerance, "End translation tolerance")
        cls._positive(rotationTolerance, "End rotation tolerance")
        
        mode: HandoffMode | None = path.getHandoffMode()
        if mode is None:
            mode = settings.handoffMode
        
        preProcessedElements: list[tuple[
            PathElement, PathElementConstraint | None
        ]] = path.getPathElementsWithConstraintsNoWaypoints(
            defaults,
            reportWarnings
        )
        
        elements: list[tuple[PathElement, PathElementConstraint | None]] = []
        for element, constraint in preProcessedElements:
            if isinstance(element, TranslationTarget):
                resolved: TranslationTarget = TranslationTarget(
                    element.translation,
                    v
                    if (v := element.intermediateHandoffRadiusMeters) is not None
                    else defaults.intermediateHandoffRadiusMeters,
                    element.handoffMode or mode
                )
                elements.append((resolved, constraint))
            else:
                elements.append((element, constraint))

        translationOrdinal: int = 0
        rotationOrdinal: int = 0
        for _, constraint in elements:
            if isinstance(constraint, TranslationTargetConstraint):
                translationOrdinal += 1
                context: str = f"Translation {translationOrdinal}: "
                
                cls._positive(
                    constraint.maxVelocityMetersPerSec,
                    f"{context}maximum velocity"
                )
                cls._positive(
                    constraint.maxAccelerationMetersPerSec2,
                    f"{context}acceleration"
                )
                cls._nonnegative(
                    constraint.minVelocityMetersPerSec,
                    f"{context}minimum velocity"
                )
            elif isinstance(constraint, RotationTargetConstraint):
                rotationOrdinal += 1
                context: str = f"Rotation {rotationOrdinal}: "

                cls._positive(
                    constraint.maxVelocityDegPerSec,
                    f"{context}maximum velocity"
                )
                cls._positive(
                    constraint.maxAccelerationDegPerSec2,
                    f"{context}acceleration"
                )
                cls._nonnegative(
                    constraint.minVelocityDegPerSec,
                    f"{context}minimum velocity"
                )
        
        rolling: bool = cast(
            TranslationTargetConstraint,
            elements[-1][1]
        ).minVelocityMetersPerSec > 0.0
        last: PathElement = path.getPathElements()[-1]
        finalHeading: float | None = (
            last.rotationTarget.rotation.radians()
            if isinstance(last, Waypoint)
            else None
        )
        
        resolvedElements: list[tuple[
            PathElement,
            PreparedPath.MotionConstraint | None
        ]] = []
        
        for element, constraint in elements:
            newConstraint: PreparedPath.MotionConstraint | None = None
            if isinstance(constraint, TranslationTargetConstraint):
                newConstraint = PreparedPath.TranslationLimits(
                    constraint.maxVelocityMetersPerSec,
                    constraint.maxAccelerationMetersPerSec2,
                    constraint.minVelocityMetersPerSec
                )
            elif isinstance(constraint, RotationTargetConstraint):
                newConstraint = PreparedPath.RotationLimits(
                    constraint.maxVelocityDegPerSec,
                    constraint.maxAccelerationDegPerSec2,
                    constraint.minVelocityDegPerSec
                )
            elif constraint is None: # Events have no motion constraints
                newConstraint = None
            else:
                raise ValueError("Prepared waypoints must be expanded")
            
            resolvedElements.append((element, newConstraint))
        
        start: PreparedPath.AuthoredStart | None = None
        if path.hasAuthoredStart():
            first: PathElement = path.getPathElements()[0]
            start = (
                PreparedPath.AuthoredStart(
                    first.translationTarget.translation,
                    first.rotationTarget.rotation
                )
                if isinstance(first, Waypoint)
                else PreparedPath.AuthoredStart(
                    cast(TranslationTarget, first).translation,
                    None
                )
            )
        
        return cls(
            start,
            path.getTankDriveDirection(),
            resolvedElements,
            PreparedPath.Defaults(
                defaults.maxVelocityMetersPerSec,
                defaults.maxAccelerationMetersPerSec2,
                defaults.maxVelocityDegPerSec,
                defaults.maxAccelerationDegPerSec2
            ),
            mode,
            translationTolerance,
            rotationTolerance,
            rolling,
            finalHeading
        )
    
    @staticmethod
    def _positive(value: float, label: str) -> None:
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{label} must be finite and positive")
    
    @staticmethod
    def _nonnegative(value: float, label: str) -> None:
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f"{label} must be finite and non-negative")
