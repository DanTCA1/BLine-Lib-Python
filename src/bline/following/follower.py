from __future__ import annotations

import enum
import math
from collections.abc import Callable
from logging import Logger, getLogger
from typing import TYPE_CHECKING, Final, Self, cast, final

import wpimath
from telemetry import TelemetryTable
from wpilib import Timer
from wpimath import (
    ChassisVelocities,
    PIDController,
    Pose2d,
    Rotation2d,
    Translation2d,
)

from bline._utils import clamp
from bline.following import (
    DriveType,
    HolonomicController,
    RotationProgress,
    TankController,
    TankRateLimiter,
    TranslationGuidance,
    TranslationProgress,
)
from bline.path import (
    DriveDirection,
    EventTrigger,
    HandoffMode,
    Path,
    PathElement,
    PreparedPath,
    TranslationTarget,
)

if TYPE_CHECKING:
    from bline.following import FollowerSession


@final
class Follower:
    """Coordinates one execution; command frameworks and robot wiring stay at its boundaries."""
    
    class RotationOverrideBehavior(enum.Enum):
        RESPECT_CONSTRAINTS = enum.auto()
        BYPASS_CONSTRAINTS = enum.auto()
    
    _logger: Final[Logger] = getLogger(__name__)
    
    # Explicit sentinel for "no active rotation target selected".
    _NO_ACTIVE_ROTATION_INDEX: Final[int] = -1
    
    # Defaults to FPGA-backed time but is overridable in tests for deterministic simulation.
    _timestampSupplier: staticmethod[[], float] = staticmethod(lambda: Timer.get_timestamp())
    
    _poseLoggingConsumer: Callable[[tuple[str, Pose2d]], None] = lambda _: None
    _translationListLoggingConsumer: Callable[[tuple[str, list[Translation2d]]], None] = lambda _: None
    _floatLoggingConsumer: Callable[[tuple[str, float]], None] = lambda _: None
    _booleanLoggingConsumer: Callable[[tuple[str, bool]], None] = lambda _: None
    
    _telemetry: TelemetryTable | None = None
    _events: Final[Callable[[], FollowerSession.EventRun]]
    _eventExecution: FollowerSession.EventRun
    
    _rotationOverrideSupplier: staticmethod[[], float] | None = None
    _rotationOverrideBehavior: RotationOverrideBehavior = RotationOverrideBehavior.BYPASS_CONSTRAINTS
    
    def _logFloat(self, name: str, value: float) -> None:
        type(self)._floatLoggingConsumer((name, value))
        if self._telemetry is not None:
            self._telemetry.log(name, value)
    
    def _logBoolean(self, name: str, value: bool) -> None:
        type(self)._booleanLoggingConsumer((name, value))
        if self._telemetry is not None:
            self._telemetry.log(name, value)
    
    def _logPose(self, name: str, value: Pose2d) -> None:
        type(self)._poseLoggingConsumer((name, value))
        if self._telemetry is not None:
            self._telemetry.log(name, value)

    def _logTranslations(self, name: str, value: list[Translation2d]) -> None:
        type(self)._translationListLoggingConsumer((name, value))
        if self._telemetry is not None:
            self._telemetry.log(name, value, element_type=Translation2d.WPIStruct)
    
    def withTelemetry(self, telemetry: TelemetryTable | None) -> Self:
        self._requireInactive()
        self._telemetry = telemetry
        return self
    
    @classmethod
    def overrideRotation(
        cls,
        supplier: Callable[[], float],
        behavior: RotationOverrideBehavior = RotationOverrideBehavior.BYPASS_CONSTRAINTS
    ) -> None:
        cls._rotationOverrideBehavior = behavior
        cls._rotationOverrideSupplier = staticmethod(supplier)
    
    @classmethod
    def clearRotationOverride(cls) -> None:
        cls._rotationOverrideSupplier = None
        cls._rotationOverrideBehavior = cls.RotationOverrideBehavior.BYPASS_CONSTRAINTS
    
    _guidance: Final[TranslationGuidance]
    _rotationController: Final[PIDController]
    
    def _configureControllers(self) -> None:
        self._rotationController.set_tolerance(math.radians(self._endRotationTolerance))
        self._rotationController.enable_continuous_input(-math.pi, math.pi)
    
    @classmethod
    def setPoseLoggingConsumer(
        cls,
        poseLoggingConsumer: Callable[[tuple[str, Pose2d]], None] | None
    ) -> None:
        cls._poseLoggingConsumer = poseLoggingConsumer or (lambda _: None)
    
    @classmethod
    def setTranslationListLoggingConsumer(
        cls,
        translationListLoggingConsumer: Callable[[tuple[str, list[Translation2d]]], None] | None
    ) -> None:
        cls._translationListLoggingConsumer = translationListLoggingConsumer or (lambda _: None)
    
    @classmethod
    def setBooleanLoggingConsumer(
        cls,
        booleanLoggingConsumer: Callable[[tuple[str, bool]], None] | None
    ) -> None:
        cls._booleanLoggingConsumer = booleanLoggingConsumer or (lambda _: None)
    
    @classmethod
    def setFloatLoggingConsumer(
        cls,
        floatLoggingConsumer: Callable[[tuple[str, float]], None] | None
    ) -> None:
        cls._floatLoggingConsumer = floatLoggingConsumer or (lambda _: None)
    
    @classmethod
    def setTimestampSupplier(
        cls,
        supplier: Callable[[], float] | None
    ) -> None:
        cls._timestampSupplier = staticmethod(supplier or (lambda: Timer.get_timestamp()))

    _sourcePath: Final[Path]
    _initialized: bool = False
    _active: bool = False
    _resetPose: bool = False
    _poseSupplier: Final[Callable[[], Pose2d]]
    _robotRelativeSpeedsSupplier: Final[Callable[[], ChassisVelocities]]
    _robotRelativeSpeedsConsumer: Final[Callable[[ChassisVelocities], None]]
    _shouldFlipPathSupplier: Callable[[], bool] | None
    _shouldMirrorPathSupplier: Callable[[], bool] | None = None
    _poseResetConsumer: Final[Callable[[Pose2d], None]]
    _executionDefaults: PreparedPath.Defaults
    _endTranslationTolerance: float
    _endRotationTolerance: float
    _rotationElementIndex: int = _NO_ACTIVE_ROTATION_INDEX
    _translationProgress: TranslationProgress
    _eventTriggerElementIndex: int = 0

    _holonomicController: HolonomicController | None = None
    _lastTimestamp: float = 0
    _pathInitStartPose: Pose2d = Pose2d()
    _rotationProgress: RotationProgress
    _tankController: TankController | None = None
    _tankFinalHeading: float | None = None
    _rollingEnd: bool = False
    _rollingHandoff: bool = False
    _executed: bool = False
    _currentRotationTargetRad: Rotation2d = Rotation2d()
    _currentRotationTargetInitRad: float = 0
    _pathElementsWithConstraints: list[tuple[
        PathElement,
        PreparedPath.MotionConstraint | None
    ]]

    _logCounter: int = 0
    _robotTranslations: list[Translation2d]
    _cachedRemainingDistance: float = 0.0
    _firedEventTriggerIndices: set[int]
    _firedEventTriggerCount: int = 0

    _driveType: Final[DriveType]
    _directionOverride: DriveDirection | None = None
    _direction: DriveDirection = DriveDirection.FORWARD
    
    # region Initialization
    
    def __init__(
        self,
        path: Path,
        config: FollowerSession.Config,
        shouldFlip: Callable[[], bool] | None,
        events: Callable[[], FollowerSession.EventRun]
    ) -> None:
        
        self._events = events
        self._sourcePath = path
        self._driveType = config.driveType
        self._poseSupplier = config.pose
        self._poseResetConsumer = config.resetPose
        self._robotRelativeSpeedsSupplier = config.measuredVelocity
        self._robotRelativeSpeedsConsumer = config.output
        self._guidance = TranslationGuidance(config.translation, config.crossTrack)
        self._rotationController = config.rotation
        self._shouldFlipPathSupplier = shouldFlip
        
        # Extra python stuff for mutable defaults
        self._pathElementsWithConstraints = []
        self._robotTranslations = []
        self._firedEventTriggerIndices = set()
    
    def withTankDriveDirection(
        self,
        direction: DriveDirection
    ) -> None:
        self._requireInactive()
        self._directionOverride = direction
    
    def withShouldFlip(
        self,
        supplier: Callable[[], bool]
    ) -> None:
        self._requireInactive()
        self._shouldFlipPathSupplier = supplier
    
    def withShouldMirror(
        self,
        supplier: Callable[[], bool]
    ) -> None:
        self._requireInactive()
        self._shouldMirrorPathSupplier = supplier
    
    def withPoseReset(
        self
    ) -> None:
        self._requireInactive()
        self._resetPose = True
    
    def _requireInactive(self) -> None:
        if self._active:
            raise RuntimeError("Cannot modify follower configuration while active")
    
    def initialize(self) -> None:
        self._initialized = False
        self._executed = False
        self._rollingHandoff = False
        self._active = True
        self._eventExecution = self._events()
        self._pathElementsWithConstraints = []
        self._cachedRemainingDistance = 0.0
        
        if ((self._driveType != DriveType.TANK) and 
            (self._directionOverride or DriveDirection.FORWARD) == DriveDirection.BACKWARD):
            self._logger.warning("FollowPath: BACKWARD tank drive direction requires DriveType.TANK")
            return
        
        prepared: PreparedPath
        try:
            prepared = PreparedPath.create(
                self._sourcePath,
                self._shouldFlipPathSupplier() if self._shouldFlipPathSupplier is not None else None,
                self._shouldMirrorPathSupplier() if self._shouldMirrorPathSupplier is not None else None
            )
        except ValueError as e:
            self._logger.warning("FollowPath: %s", e)
            return

        self._direction: DriveDirection = (
            self._directionOverride or prepared.direction
            if self._driveType == DriveType.TANK
            else DriveDirection.FORWARD
        )
        self._executionDefaults = prepared.defaults
        self._endTranslationTolerance = prepared.translationTolerance
        self._endRotationTolerance = prepared.rotationToleranceDegrees
        self._pathElementsWithConstraints = prepared.elements
        self._rollingEnd = prepared.rollingEnd
        self._tankFinalHeading = prepared.tankFinalHeading
        if self._resetPose:
            if prepared.authoredStart is not None:
                self._poseResetConsumer(
                    prepared.authoredStart.pose(self._poseSupplier().rotation())
                )
            else:
                self._logger.warning(
                    "FollowPath: Pose reset skipped because the path has no authored start"
                )
        
        # Reset traversal state for a fresh command run.
        self._rotationElementIndex = self._NO_ACTIVE_ROTATION_INDEX
        self._eventTriggerElementIndex = 0
        self._firedEventTriggerIndices.clear()
        self._firedEventTriggerCount = 0
        self._lastTimestamp = self._timestampSupplier()
        self._pathInitStartPose = self._poseSupplier()
        initialMeasured: ChassisVelocities = self._robotRelativeSpeedsSupplier()
        
        if not self._finite(
            self._pathInitStartPose.x, 
            self._pathInitStartPose.y, 
            self._pathInitStartPose.rotation().radians(),
            initialMeasured.vx,
            initialMeasured.vy,
            initialMeasured.omega,
            self._lastTimestamp
        ):
            self._failExecution("Non-finite initial pose, measured velocity, or timestamp")
            return
        
        self._holonomicController = (
            None
            if self._driveType == DriveType.TANK 
            else HolonomicController(initialMeasured, self._pathInitStartPose.rotation())
        )
        self._tankController = (
            TankController(initialMeasured)
            if self._driveType == DriveType.TANK
            else None
        )
        self._translationProgress = TranslationProgress(
            self._pathElementsWithConstraints,
            self._pathInitStartPose
        )
        self._rotationProgress = RotationProgress(
            [element for element, _ in self._pathElementsWithConstraints],
            self._pathInitStartPose
        )
        self._currentRotationTargetInitRad = self._pathInitStartPose.rotation().radians()
        self._rotationController.reset()
        self._guidance.reset(self._endTranslationTolerance)
        self._configureControllers()
        self._initialized = True
        
        self._logCounter = 0
        
        pathTranslations: list[Translation2d] = [
            element.translation
            for element, _ 
            in self._pathElementsWithConstraints
            if isinstance(element, TranslationTarget)
        ]
        self._logBoolean(
            "FollowPath/useTRatioBasedTranslationHandoffs",
            prepared.handoffMode == HandoffMode.PROGRESS
        )
        self._logTranslations(
            "FollowPath/pathTranslations",
            pathTranslations
        )
    
    # endregion
    # region Execution
    
    def execute(self) -> None:
        if not self._initialized:
            self._stopCommandedMotion()
            return
        
        now: float = self._timestampSupplier()
        dt: float = now - self._lastTimestamp
        self._lastTimestamp = now
        self._logFloat("FollowPath/dtSeconds", dt)
        
        currentPose: Pose2d = self._poseSupplier()
        measured: ChassisVelocities = self._robotRelativeSpeedsSupplier()
        if not self._finite(
            currentPose.x, 
            currentPose.y, 
            currentPose.rotation().radians(),
            measured.vx,
            measured.vy,
            measured.omega,
            now,
            dt
        ):
            self._failExecution("Non-finite pose, measured velocity, or timestamp")
            return
        if dt <= 0: return
        self._executed = True
        
        previousTranslationIndex: int = self._translationProgress.index()
        self._translationProgress.advance(currentPose)
        translationHandoffOccurred: bool = (
            self._translationProgress.index() != previousTranslationIndex
        )
        self._logBoolean(
            "FollowPath/translationHandoffOccurred",
            translationHandoffOccurred
        )
        if translationHandoffOccurred:
            self._logFloat(
                "FollowPath/translationHandoffFromIndex",
                previousTranslationIndex
            )
            self._logFloat(
                "FollowPath/translationHandoffToIndex",
                self._translationProgress.index()
            )
        currentSegment: TranslationProgress.Segment = (
            self._translationProgress.segment(currentPose)
        )
        self._logFloat(
            "FollowPath/currentSegmentLengthMeters",
            currentSegment.segmentLength
        )
        self._logFloat(
            "FollowPath/currentSegmentProgress",
            currentSegment.segmentProgress
        )
        self._logFloat(
            "FollowPath/currentSegmentDegenerate",
            currentSegment.isDegenerate()
        )
        
        # Translation handoff authorizes projection onto the connected next leg. It never
        # replaces the geometric heading progress with the next segment's start heading
        lastRotationElementIndex: int = self._rotationElementIndex
        rotationSample: RotationProgress.Sample = (
            self._rotationProgress.update(
                currentPose.translation(),
                self._translationProgress.index()
            )
        )
        self._rotationElementIndex = (
            rotationSample.activeIndex
            if rotationSample.activeIndex >= 0
            else self._NO_ACTIVE_ROTATION_INDEX
        )
        
        if lastRotationElementIndex != self._rotationElementIndex:
            self._currentRotationTargetInitRad = currentPose.rotation().radians()
            self._logFloat(
                "FollowPath/rotationElementIndex",
                self._rotationElementIndex
            )
        self._logBoolean(
            "FollowPath/rotationHasActiveTarget",
            rotationSample.activeIndex >= 0
        )
        self._logFloat(
            "FollowPath/rotationPreviousElementIndex",
            rotationSample.previousIndex
        )
        self._logFloat(
            "FollowPath/segmentProgress",
            rotationSample.intervalProgress
        )
        
        # Events retain their translation-segment progress and authored ordering.
        self._processEventTriggers(currentPose)
        
        # Combine distance and cross-track feedback before drivetrain-specific control.
        targetTranslation: Translation2d = self._translationProgress.target()
        remainingDistance: float = self._translationProgress.remainingDistance(currentPose)
        self._cachedRemainingDistance = remainingDistance
        finalPositionReached: bool = (
            self._translationProgress.isLast() 
            and remainingDistance <= self._endTranslationTolerance
        )
        if finalPositionReached and self._rollingEnd:
            # Preserve the achievable incoming command, including final queued events.
            # Do not invent an instantaneous speed/heading change at the endpoint.
            self._rollingHandoff = True
            if self._driveType == DriveType.TANK:
                # A tank retains its body-frame forward speed and turn rate. Reprojecting
                # the previous field vector at a newer heading would introduce lateral motion.
                command: TankRateLimiter.Velocity = (
                    cast(TankController, self._tankController).commandedVelocity()
                )
                self._robotRelativeSpeedsConsumer(
                    ChassisVelocities(command.forward, 0, command.omega)
                )
            else:
                self._robotRelativeSpeedsConsumer(
                    cast(
                        HolonomicController,
                        self._holonomicController
                    ).robotRelativeCommand(currentPose.rotation())
                )
            return
        
        translationConstraint: PreparedPath.TranslationLimits = cast(
            PreparedPath.TranslationLimits,
            self._pathElementsWithConstraints[self._translationProgress.index()][1]
        )
        crossTrack: TranslationProgress.CrossTrack = (
            self._translationProgress.crossTrack(currentPose)
        )
        requested: TranslationGuidance.Result = (
            self._guidance.calculate(
                currentPose,
                targetTranslation,
                remainingDistance,
                crossTrack,
                translationConstraint,
                self._rollingEnd or remainingDistance > self._endTranslationTolerance
            )
        )
        vx: float = requested.vx
        vy: float = requested.vy
        self._logPose(
            "FollowPath/closestPoint",
            Pose2d(crossTrack.closestPoint, currentPose.rotation())
        )
        self._logFloat(
            "FollowPath/crossTrackError",
            crossTrack.errorMeters
        )
        self._logFloat(
            "FollowPath/rawTranslationControllerOutput",
            requested.rawSpeed
        )
        self._logFloat(
            "FollowPath/clampedTranslationControllerOutput",
            requested.clampedSpeed
        )
        self._logFloat(
            "FollowPath/translationControllerOutput",
            requested.speed
        )
        self._logFloat(
            "FollowPath/minTranslationVelocityMetersPerSec",
            translationConstraint.minVelocityMetersPerSec
        )
        self._logFloat(
            "FollowPath/maxTranslationVelocityMetersPerSec",
            translationConstraint.maxVelocityMetersPerSec
        )
        self._logBoolean(
            "FollowPath/translationMinimumApplied",
            requested.minimumApplied
        )
        self._logFloat(
            "FollowPath/crossTrackControllerOutput",
            requested.crossTrackOutput
        )
        
        # Final settling is deliberately separate from intermediate geometric interpolation.
        if finalPositionReached and not self._rollingEnd and self._driveType != DriveType.TANK:
            vx, vy = 0, 0
            
        targetRotationRad: float = (
            self._rotationProgress.finalHeadingRadians()
            if finalPositionReached
            else rotationSample.headingRadians
        )
        
        constraintIndex: int = (
            self._rotationProgress.finalElementIndex()
            if finalPositionReached
            else (
                rotationSample.activeIndex
                if rotationSample.activeIndex >= 0
                else -1
            )
        )
        
        rotationConstraint: PreparedPath.RotationLimits = (
            cast(
                PreparedPath.RotationLimits,
                self._pathElementsWithConstraints[constraintIndex][1]
            )
            if constraintIndex >= 0
            else PreparedPath.RotationLimits(
                self._executionDefaults.maxVelocityDegPerSec,
                self._executionDefaults.maxAccelerationDegPerSec2
            )
        )
        
        self._currentRotationTargetRad = Rotation2d(
            self._rotationProgress.finalHeadingRadians()
            if finalPositionReached
            else (
                self._rotationProgress.finalHeadingRadians()
                if finalPositionReached
                else targetRotationRad
            )
        )
        
        if finalPositionReached: 
            self._rotationElementIndex = self._rotationProgress.finalElementIndex()
        if constraintIndex >= 0:
            self._logPose(
                "FollowPath/rotationTargetPose",
                self._rotationProgress.targetPose(constraintIndex)
            )
        
        tankTarget: TankController.Target | None = None
        if self._driveType == DriveType.TANK:
            norm: float = math.hypot(vx, vy)
            scale: float = (
                translationConstraint.maxVelocityMetersPerSec / norm
                if norm > translationConstraint.maxVelocityMetersPerSec
                else 1.0
            )
            tankTarget = cast(TankController, self._tankController).target(
                vx * scale,
                vy * scale,
                currentPose,
                finalPositionReached,
                self._tankFinalHeading,
                math.radians(self._endRotationTolerance),
                self._direction
            )
            targetRotationRad = tankTarget.heading
            self._currentRotationTargetRad = Rotation2d(targetRotationRad)
        
        targetRotationRad = wpimath.angle_modulus(targetRotationRad)
        rotationPidOutput: float = (
            0
            if tankTarget is not None and not tankTarget.steer
            else self._rotationController.calculate(
                currentPose.rotation().radians(),
                targetRotationRad
            )
        )
        rotationErrorRad: float = wpimath.angle_modulus(
            targetRotationRad - currentPose.rotation().radians()
        )
        rawOmega: float = rotationPidOutput
        maxOmegaRadPerSec: float = math.radians(rotationConstraint.maxVelocityDegPerSec)
        minOmegaRadPerSec: float = math.radians(rotationConstraint.minVelocityDegPerSec)
        clampedOmega: float = clamp(rawOmega, -maxOmegaRadPerSec, maxOmegaRadPerSec)
        shouldApplyRotationMinimum: bool = (
            abs(rotationErrorRad) > math.radians(self._endRotationTolerance)
        )
        omega: float = TranslationGuidance.minimumMagnitude(
            clampedOmega,
            minOmegaRadPerSec,
            maxOmegaRadPerSec,
            rotationErrorRad,
            shouldApplyRotationMinimum
        )
        rotationMinimumApplied: bool = abs(omega) > abs(clampedOmega) + 1e-9
        
        if (
            (tankTarget is not None and not tankTarget.steer)
            or (
                self._driveType != DriveType.TANK
                and finalPositionReached
                and abs(rotationErrorRad) <= math.radians(self._endRotationTolerance)
            )
        ):
            omega = 0
            rotationMinimumApplied = False
        
        activeRotationOverrideSupplier: Callable[[], float] | None = (
            self._rotationOverrideSupplier
        )
        activeRotationOverrideBehavior: Follower.RotationOverrideBehavior = (
            self._rotationOverrideBehavior
        )
        rotationOverrideActive: bool = activeRotationOverrideSupplier is not None
        rotationOverrideBypassesConstraints: bool = (
            rotationOverrideActive
            and activeRotationOverrideBehavior 
            == Follower.RotationOverrideBehavior.BYPASS_CONSTRAINTS
        )
        rotationOverrideOmegaRadPerSec: float = 0.0
        if rotationOverrideActive:
            rotationOverrideOmegaRadPerSec = activeRotationOverrideSupplier()
            omega = rotationOverrideOmegaRadPerSec
            rotationMinimumApplied = False
        
        # Apply drivetrain limits and emit one robot-relative command.
        if not self._finite(vx, vy, omega):
            self._failExecution("Non-finite controller output")
            return
        
        targetSpeeds: ChassisVelocities
        if tankTarget is not None:
            self._tankController = cast(TankController, self._tankController)
            limited: TankRateLimiter.Result = self._tankController.limit(
                tankTarget,
                omega,
                TankRateLimiter.Limits(
                    translationConstraint.maxAccelerationMetersPerSec2,
                    math.radians(rotationConstraint.maxAccelerationDegPerSec2),
                    translationConstraint.maxVelocityMetersPerSec,
                    maxOmegaRadPerSec
                ),
                dt,
                self._direction
            )
            outputOmega: float = (
                rotationOverrideOmegaRadPerSec
                if rotationOverrideBypassesConstraints
                else limited.velocity.omega
            )
            
            if (
                finalPositionReached 
                and not rotationOverrideActive 
                and not tankTarget.steer
            ): 
                outputOmega = 0
            
            self._tankController.overrideOmega(outputOmega)
            robotRelative: ChassisVelocities = ChassisVelocities(
                limited.velocity.forward,
                0,
                outputOmega
            )
            self._robotRelativeSpeedsConsumer(robotRelative)
            targetSpeeds = robotRelative.to_field_relative(currentPose.rotation())
            
        else:
            self._holonomicController = cast(
                HolonomicController,
                self._holonomicController
            )
            targetSpeeds = self._holonomicController.limit(
                vx,
                vy,
                omega,
                dt,
                translationConstraint,
                rotationConstraint,
                finalPositionReached,
                abs(rotationErrorRad) <= math.radians(self._endRotationTolerance),
                rotationOverrideActive,
                rotationOverrideBypassesConstraints
            )
            self._robotRelativeSpeedsConsumer(
                targetSpeeds.to_robot_relative(currentPose.rotation())
            )
        
        if self._logCounter % 3 == 0:
            self._robotTranslations.append(currentPose.translation())
            
            # Limit memory usage by keeping only the most recent points
            if len(self._robotTranslations) > 300:
                # Trim in batches, retaining the most recent 250 samples.
                del self._robotTranslations[:-250]
            
            self._logTranslations(
                "FollowPath/robotTranslations",
                self._robotTranslations
            )
        
        # Since the original code uses var++, this operation must be after the if
        self._logCounter += 1
        
        self._logFloat(
            "FollowPath/remainingPathDistanceMeters",
            self._cachedRemainingDistance
        )
        self._logFloat(
            "FollowPath/translationElementIndex",
            self._translationProgress.index()
        )
        self._logFloat(
            "FollowPath/rotationElementIndex",
            self._rotationElementIndex
        )
        self._logFloat(
            "FollowPath/targetRotationDeg",
            math.degrees(targetRotationRad)
        )
        self._logFloat(
            "FollowPath/rawRotationControllerOutput",
            rawOmega
        )
        self._logFloat(
            "FollowPath/clampedRotationControllerOutput",
            clampedOmega
        )
        self._logFloat(
            "FollowPath/rotationControllerOutput",
            omega
        )
        self._logFloat(
            "FollowPath/rotationPidOutputRadPerSec",
            rotationPidOutput
        )
        self._logBoolean(
            "FollowPath/rotationOverrideActive",
            rotationOverrideActive
        )
        self._logBoolean(
            "FollowPath/rotationOverrideBypassesConstraints",
            rotationOverrideBypassesConstraints
        )
        self._logFloat(
            "FollowPath/rotationOverrideOmegaRadPerSec",
            rotationOverrideOmegaRadPerSec
        )
        self._logFloat(
            "FollowPath/outputOmegaRadPerSec",
            targetSpeeds.omega
        )
        self._logFloat(
            "FollowPath/minRotationVelocityDegPerSec",
            rotationConstraint.minVelocityDegPerSec
        )
        self._logFloat(
            "FollowPath/maxRotationVelocityDegPerSec",
            rotationConstraint.maxVelocityDegPerSec
        )
        self._logBoolean(
            "FollowPath/rotationMinimumApplied",
            rotationMinimumApplied
        )
        self._logFloat(
            "FollowPath/rotationErrorDeg",
            (self._currentRotationTargetRad - currentPose.rotation()).degrees()
        )
        self._logFloat(
            "FollowPath/currentRotationTargetInitRad",
            self._currentRotationTargetInitRad
        )
        self._logFloat(
            "FollowPath/eventTriggerElementIndex",
            self._eventTriggerElementIndex
        )
        self._logFloat(
            "FollowPath/eventTriggersFiredCount",
            self._firedEventTriggerCount
        )
    
    # endregion

    def _stopCommandedMotion(self) -> None:
        zeroSpeeds: ChassisVelocities = ChassisVelocities()
        self._robotRelativeSpeedsConsumer(zeroSpeeds)
        if self._holonomicController is not None:
            self._holonomicController.stop()
        if self._tankController is not None:
            self._tankController.stop()
    
    def _processEventTriggers(
        self,
        currentPose: Pose2d,
        completed: bool = False
    ) -> None:
        while (self._eventTriggerElementIndex < len(self._pathElementsWithConstraints)):
            element, _ = self._pathElementsWithConstraints[self._eventTriggerElementIndex]
            if not isinstance(element, EventTrigger):
                self._eventTriggerElementIndex += 1
                continue
            
            if self._eventTriggerElementIndex in self._firedEventTriggerIndices:
                self._eventTriggerElementIndex += 1
                continue
            
            if (
                not completed 
                and not self._translationProgress.eventReached(
                    self._eventTriggerElementIndex,
                    currentPose
                )
            ):
                break
            
            trigger: EventTrigger = element
            self._eventExecution.enqueue(trigger.libKey)
            self._firedEventTriggerIndices.add(self._eventTriggerElementIndex)
            self._firedEventTriggerCount += 1
            self._eventTriggerElementIndex += 1
    
    # region Finished
    
    def isFinished(self) -> bool:
        if not self._initialized: return True
        if not self._executed: return False
        lastTranslation: bool = self._translationProgress.isLast()
        atPosition: bool = (
            lastTranslation 
            and self._translationProgress.remainingDistance(self._poseSupplier())
                <= self._endTranslationTolerance
        )
        measuredHeading: float = self._poseSupplier().rotation().radians()
        finalHeading: float = (
            self._tankFinalHeading or measuredHeading
            if self._driveType == DriveType.TANK
            else self._rotationProgress.finalHeadingRadians()
        )
        atRotation: bool = (
            abs(wpimath.angle_modulus(finalHeading - measuredHeading))
                <= math.radians(self._endRotationTolerance)
        )
        finished: bool = (
            self._rollingHandoff
            if self._rollingEnd
            else atPosition and atRotation
        )
        
        self._logBoolean(
            "FollowPath/finished",
            finished
        )
        self._logBoolean(
            "FollowPath/finishedIsLastRotationElement", 
            self._rotationSampleAtEnd()
        )
        self._logBoolean(
            "FollowPath/finishedIsLastTranslationElement",
            lastTranslation
        )
        self._logBoolean(
            "FollowPath/finishedTranslationAtSetpoint",
            atPosition
        )
        self._logBoolean(
            "FollowPath/finishedRotationAtSetpoint",
            atRotation
        )
        
        return finished
    
    # endregion
    
    def _rotationSampleAtEnd(self) -> bool:
        return(
            self._rotationElementIndex == self._NO_ACTIVE_ROTATION_INDEX
            or self._rotationElementIndex == self._rotationProgress.finalElementIndex()
        )
    
    def end(self, interrupted: bool) -> None:
        # Reaching the final tolerance completes the final segment, just as an
        # intermediate handoff completes its segment. Its remaining events must
        # not depend on physically crossing the exact endpoint. Faults and
        # cancellation never dispatch unreached events.
        if (
            self._active
            and not interrupted
            and self._initialized
            and self.isFinished()
        ):
            self._processEventTriggers(self._poseSupplier(), completed=True)
        
        self._active = False
        if interrupted: 
            self._cancelPendingEvents()
        if interrupted or not self._initialized or not self._rollingHandoff:
            self._stopCommandedMotion()
    
    def _cancelPendingEvents(self) -> None:
        if self._eventExecution is not None:
            self._eventExecution.cancel()
    
    def _failExecution(self, message: str) -> None:
        self._logger.warning("FollowPath: %s", message)
        self._initialized = False
        self._cancelPendingEvents()
        self._stopCommandedMotion()
    
    @classmethod
    def _finite(cls, *values: float) -> bool:
        return all(math.isfinite(value) for value in values)
    
    def getCurrentRotationElementIndex(self) -> int:
        return self._rotationElementIndex
    
    def getCurrentTranslationElementIndex(self) -> int:
        return(
            0 
            if self._translationProgress is None 
            else self._translationProgress.index()
        )
    
    def getRemainingPathDistanceMeters(self) -> float:
        if (
            not self._initialized
            or not self._pathElementsWithConstraints
            or not self._translationProgress 
        ):
            return 0.0
        
        return self._translationProgress.remainingDistance(self._poseSupplier())
