import enum
from abc import ABC, abstractmethod
from collections.abc import Callable
from dataclasses import dataclass
from typing import Final, Self, final

from telemetry import TelemetryTable
from wpilib import Alliance, MatchState
from wpimath import ChassisVelocities, PIDController, Pose2d, Translation2d

from bline.following import DriveType, Follower
from bline.path import DriveDirection, Path


@final
class FollowerSession:
    """
    Lifecycle bridge used by the two command adapters.
    Internal library API, public only for access across packages. Robot code should use
    FollowPath or FollowPathV2; traversal and controllers remain package-private.
    """

    class EventRun(ABC):
        """One execution's reached events. Dispatch and command ownership belong to the adapter."""
        @abstractmethod
        def enqueue(self, key: str) -> None: ...
        
        @abstractmethod
        def cancel(self) -> None: ...

    class RotationOverrideBehavior(enum.Enum):
        RESPECT_CONSTRAINTS = enum.auto()
        BYPASS_CONSTRAINTS = enum.auto()
        
    @dataclass
    class Config:
        driveType: DriveType
        pose: Callable[[], Pose2d]
        resetPose: Callable[[Pose2d], None]
        measuredVelocity: Callable[[], ChassisVelocities]
        output: Callable[[ChassisVelocities], None]
        translation: PIDController
        rotation: PIDController
        crossTrack: PIDController
        
        def __post_init__(self) -> None:
            if self.driveType is None: raise ValueError("driveType must be specified")
            if self.pose is None: raise ValueError("poseSupplier must be specified")
            if self.resetPose is None: raise ValueError("resetPose must be specified")
            if self.measuredVelocity is None: raise ValueError("measuredRobotRelativeVelocity must be specified")
            if self.output is None: raise ValueError("robotRelativeOutput must be specified")
            if self.translation is None: raise ValueError("translationController must be specified")
            if self.rotation is None: raise ValueError("rotationController must be specified")
            if self.crossTrack is None: raise ValueError("crossTrackController must be specified")
            if self.translation == self.rotation or self.rotation == self.crossTrack or self.translation == self.crossTrack:
                raise ValueError("translation, rotation, and cross-track controllers need separate PID controllers")
    
    _follower: Final[Follower]
    
    def __init__(
        self,
        path: Path,
        config: Config,
        flip: Callable[[], bool] | None,
        events: Callable[[], EventRun]
    ) -> None:
        self._follower = Follower(path, config, flip, events)
    
    def withTelemetry(self, table: TelemetryTable | None) -> Self:
        self._follower.withTelemetry(table)
        return self # I'm not sure why only this function returns self
    
    def withPoseReset(self) -> None:
        self._follower.withPoseReset()
        
    def withTankDriveDirection(self, direction: DriveDirection) -> None:
        self._follower.withTankDriveDirection(direction)
    
    def withShouldFlip(self, flip: Callable[[], bool]) -> None:
        self._follower.withShouldFlip(flip)
    
    def withShouldMirror(self, mirror: Callable[[], bool]) -> None:
        self._follower.withShouldMirror(mirror)
    
    def initialize(self) -> None:
        self._follower.initialize()
    
    def execute(self) -> None:
        self._follower.execute()
        
    def isFinished(self) -> bool:
        return self._follower.isFinished()
    
    def end(self, interrupted: bool) -> None:
        self._follower.end(interrupted)
    
    def getCurrentTranslationElementIndex(self) -> int:
        return self._follower.getCurrentTranslationElementIndex()
    
    def getCurrentRotationElementIndex(self) -> int:
        return self._follower.getCurrentRotationElementIndex()
    
    def getRemainingPathDistanceMeters(self) -> float:
        return self._follower.getRemainingPathDistanceMeters()
    
    
    @classmethod
    def redAlliance(cls) -> bool:
        return MatchState.get_alliance() == Alliance.RED
    
    @classmethod
    def overrideRotation(
        cls,
        supplier: Callable[[], float],
        behavior: RotationOverrideBehavior
    ) -> None:
        Follower.overrideRotation(
            supplier,
            Follower.RotationOverrideBehavior[behavior.name]
        )

    @classmethod
    def clearRotationOverride(cls) -> None:
        Follower.clearRotationOverride()
    
    @classmethod
    def setTimestampSupplier(
        cls,
        clock: Callable[[], float] | None
    ) -> None:
        Follower.setTimestampSupplier(clock)
    
    @classmethod
    def setPoseLoggingConsumer(
        cls,
        consumer: Callable[[tuple[str, Pose2d]], None]
    ) -> None:
        Follower.setPoseLoggingConsumer(consumer)
    
    @classmethod
    def setTranslationListLoggingConsumer(
        cls,
        consumer: Callable[[tuple[str, list[Translation2d]]], None]
    ) -> None:
        Follower.setTranslationListLoggingConsumer(consumer)
    
    @classmethod
    def setFloatLoggingConsumer(
        cls,
        consumer: Callable[[tuple[str, float]], None]
    ) -> None:
        Follower.setFloatLoggingConsumer(consumer)
    
    @classmethod
    def setBooleanLoggingConsumer(
        cls,
        consumer: Callable[[tuple[str, bool]], None]
    ) -> None:
        Follower.setBooleanLoggingConsumer(consumer)
