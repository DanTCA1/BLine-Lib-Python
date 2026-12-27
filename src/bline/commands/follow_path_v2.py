import enum
from collections.abc import Callable
from typing import Final, final

from commands2 import Command, CommandScheduler, Subsystem
from telemetry import TelemetryTable
from wpimath import ChassisVelocities, PIDController, Pose2d, Translation2d

from bline.commands import PendingEvents
from bline.following import DriveType, FollowerSession
from bline.path import DriveDirection, Path


@final
class FollowPathV2(Command):
    """
    Point-to-point following through WPILib Commands v2.

    Construct a reusable `Builder` with robot wiring, then configure execution
    choices on each returned command. A command reads a fresh copy of its source
    path when execution begins. Pose reset is off by default. Tank direction comes
    from the path unless overridden; missing direction means Forward. Backward
    travel does not reverse element order. All velocities supplied and returned by
    the robot callbacks are robot-relative, in m/s and rad/s. Translation/CTE PID
    inputs use metres; heading PID inputs use radians.
    
    The drive requirement prevents simultaneous commands from sharing these PID
    controllers. Supply a distinct controller set for independently running
    drivetrains. Controller tuning, including integral limits and period, is
    retained; accumulated state resets each execution.
    """
    
    @staticmethod
    def _createEvents() -> PendingEvents:
        events = PendingEvents()
        
        # All events must be separate and continue running when the path following ends
        sub = Subsystem()
        sub.__setattr__("periodic", lambda: events.dispatch())
        CommandScheduler.get_instance().register_subsystem(sub)
        
        return events
    
    _EVENTS:   Final[PendingEvents] = _createEvents()
    _follower: Final[FollowerSession]
    
    class RotationOverrideBehavior(enum.Enum):
        """Determines how a rotation override interacts with BLine's normal constraints."""
        
        RESPECT_CONSTRAINTS = enum.auto()
        """
        The supplied omega replaces the rotation PID output before BLine applies its
        existing rotational velocity and acceleration limits.
        """
        
        BYPASS_CONSTRAINTS = enum.auto()
        """
        BLine still rate-limits translation, but the supplied omega is restored after
        path-follower limiting so the caller owns the final rotational command.
        """
    
    @classmethod
    def registerEventTrigger(
        cls,
        key: str,
        action: Callable[[], None] | Command
    ) -> None:
        """
        Registers a short non-blocking action or command. Reached events run on the default scheduler's next
        scheduler cycle, outside the follower. Re-registering a key affects future queued events.

        Args:
            key: event key in authored paths
            action: command or callback; must not block the robot loop
        """
        if isinstance(action, Command):
            cls._EVENTS.register(key, lambda: CommandScheduler.get_instance().schedule(action))
        elif callable(action):
            cls._EVENTS.register(key, action)
        else:
            raise TypeError(f"Expected a Command or callable, got {action!r}")

    @classmethod
    def clearPendingEventTriggers(cls) -> None:
        """Clears all pending event triggers. Does not affect events already scheduled."""
        cls._EVENTS.clear()
    
    @classmethod
    def overrideRotation(
        cls,
        supplier: Callable[[], float],
        behavior: RotationOverrideBehavior = RotationOverrideBehavior.BYPASS_CONSTRAINTS
    ) -> None:
        """
        Overrides rotation globally for both Commands v2 and v3 followers.
        
        The supplier is called every execution cycle while active and must return
        omega in radians per second. Bypasses BLine's rotational velocity and
        acceleration limits by default so the caller owns the final path-follower
        omega command. Use `RotationOverrideBehavior.RESPECT_CONSTRAINTS` to keep
        BLine's normal rotational limits.
        
        Call `ClearRotationOverride()` when the override should stop affecting path following.

        Args:
            supplier: supplies omega in radians per second
            behavior: whether the supplied omega should respect or bypass BLine constraints. 
                Defaults to RotationOverrideBehavior.BYPASS_CONSTRAINTS.
        """
        if behavior == None:
            raise ValueError("Rotation override behavior must not be null")
        FollowerSession.overrideRotation(supplier, FollowerSession.RotationOverrideBehavior[behavior.name])
        
    @classmethod
    def clearRotationOverride(cls) -> None:
        """Clears the active rotation override, restoring normal path rotation control."""
        FollowerSession.clearRotationOverride()
    
    @classmethod
    def setPoseLoggingConsumer(
        cls,
        consumer: Callable[[tuple[str, Pose2d]], None]
    ) -> None:
        """
        Sets the consumer for logging pose data during path following.
        
        The consumer receives pairs of (key, Pose2d) for various internal poses
        such as closest points on path segments.

        Args:
            consumer: The consumer to receive pose logging data, or null to disable
        """
        FollowerSession.setPoseLoggingConsumer(consumer)
    
    @classmethod
    def setTranslationListLoggingConsumer(
        cls,
        consumer: Callable[[tuple[str, list[Translation2d]]], None]
    ) -> None:
        """
        Sets the consumer for logging translation arrays during path following.
        
        The consumer receives pairs of (key, Translation2d[]) for data such as path
        waypoints and robot position history.

        Args:
            consumer: The consumer to receive translation list data, or null to disable
        """
        FollowerSession.setTranslationListLoggingConsumer(consumer)
    
    @classmethod
    def setBooleanLoggingConsumer(
        cls,
        consumer: Callable[[tuple[str, bool]], None]
    ) -> None:
        """
        Sets the consumer for logging boolean values during path following.
        
        The consumer receives pairs of (key, Boolean) for state flags such as
        completion status.

        Args:
            consumer: The consumer to receive boolean logging data, or null to disable
        """
        FollowerSession.setBooleanLoggingConsumer(consumer)
    
    @classmethod
    def setFloatLoggingConsumer(
        cls,
        consumer: Callable[[tuple[str, float]], None]
    ) -> None:
        """
        Sets the consumer for logging numeric values during path following.
        
        The consumer receives pairs of (key, Float) for various metrics such as
        remaining distance, controller outputs, and target indices.

        Args:
            consumer: The consumer to receive float logging data, or null to disable
        """
        FollowerSession.setFloatLoggingConsumer(consumer)
    
    @classmethod
    def _setTimestampSupplier(
        cls,
        supplier: Callable[[], float]
    ) -> None:
        """
        Internal debug method for running tests within a controlled time environment.
        Takes standard system time when null.

        Args:
            supplier: The supplier to provide timestamps in seconds, or null to disable
        """
        FollowerSession.setTimestampSupplier(supplier)
        
    @final
    class Builder:
        """
        Stable robot configuration, shared by the independently configured
        commands it builds.
        """
        _drive: Final[Subsystem]
        _config: Final[FollowerSession.Config]
        _shouldFlip: Callable[[], bool]
        _telemetry: TelemetryTable
        
        def __init__(
            self,
            driveType: DriveType,
            drive: Subsystem,
            poseSupplier: Callable[[], Pose2d],
            resetPose: Callable[[Pose2d], None],
            measuredVelocity: Callable[[], ChassisVelocities],
            output: Callable[[ChassisVelocities], None],
            translation: PIDController,
            rotation: PIDController,
            crossTrack: PIDController
        ) -> None:
            """
            Args:
                driveType: drivetrain model required by this robot
                drive: requirement claimed while following
                poseSupplier: measured field-relative pose
                resetPose: odometry reset callback, used only by commands with pose reset enabled
                measuredVelocity: measured robot-relative velocity, not the last requested output
                output: robot-relative velocity command (m/s, m/s, rad/s)
                translation: translation distance PID (metres to m/s)
                rotation: continuous heading PID (radians to rad/s)
                crossTrack: cross-track distance PID (metres to m/s)
            """
            
            if drive is None:
                raise ValueError("Drive subsystem must not be null")
            
            self._drive = drive
            self._config = FollowerSession.Config(
                driveType,
                poseSupplier,
                resetPose,
                measuredVelocity,
                output,
                translation,
                rotation,
                crossTrack
            )
        
        def withShouldFlip(
            self,
            supplier: Callable[[], bool]
        ) -> "FollowPathV2.Builder":
            """
            Sets the policy copied into subsequently built commands; it is sampled
            once per run.
            
            Args:
                supplier: true for flipped, false for unflipped
            Returns:
                this builder for chaining
            """
            if supplier is None:
                raise ValueError("ShouldFlip supplier must not be null")
            self._shouldFlip = supplier
            return self
        
        def withTelemetry(
            self,
            table: TelemetryTable
        ) -> "FollowPathV2.Builder":
            """
            Logs the existing BLine signals under this table in subsequently built
            commands. Legacy logging callbacks remain available and still receive
            the same values.
            
            Args:
                telemetry: application-owned WPILib telemetry table, or null to disable
            Returns:
                this builder for chaining
            """
            self._telemetry = table
            return self
        
        def withDefaultShouldFlip(self) -> "FollowPathV2.Builder":
            """
            Configures this builder to flip for the red alliance
            (unknown means unflipped).
            
            Returns:
                this builder for chaining
            """
            return self.withShouldFlip(lambda: FollowerSession.redAlliance())
        
        def build(
            self,
            path: Path
        ) -> "FollowPathV2":
            """
            Creates a command without enabling pose reset. Without a flip
            policy, the source path's transform state is preserved. Later changes
            to this builder do not affect this command.

            Args:
                path: mutable authored path, snapshotted at each execution
            Returns:
                a new independently configurable command
            """
            
            return FollowPathV2(
                self._drive,
                FollowerSession(
                    path,
                    self._config,
                    self._shouldFlip,
                    lambda: FollowPathV2._EVENTS.begin()
                ).withTelemetry(self._telemetry)
            )
    
    def __init__(
        self,
        drive: Subsystem,
        follower: FollowerSession
    ) -> None:
        """
        Internal method that should only ever be called by the Builder. 
        Use `FollowPathV2.Builder.build()` to create a command.
        
        Args:
            drive: The drive subsystem to require while following the path
            follower: The follower session to use for following the path
        """
        self._follower = follower
        super().add_requirements(drive)
    
    def withPoseReset(self) -> "FollowPathV2":
        """
        Enables reset to an authored start on every execution. A path without an
        authored start reports one warning and skips reset; its execution origin
        is the measured pose instead.

        Returns:
            this command for chaining
        """
        self._follower.withPoseReset()
        return self
    
    def withShouldFlip(
        self,
        supplier: Callable[[], bool]
    ) -> "FollowPathV2":
        """
        Overrides only this command's flip policy, evaluated once per execution.

        Args:
            supplier: desired flipped state
        Returns:
            this command for chaining
        """
        self._follower.withShouldFlip(supplier)
        return self
    
    def withShouldMirror(
        self,
        supplier: Callable[[], bool]
    ) -> "FollowPathV2":
        """
        Overrides only this command's reflection policy, evaluated once per execution.

        Args:
            supplier: desired mirrored state
        Returns:
            this command for chaining
        """
        self._follower.withShouldMirror(supplier)
        return self
    
    def withTankDriveDirection(
        self,
        direction: DriveDirection
    ) -> "FollowPathV2":
        """
        Overrides this command's saved path direction. Without an override,
        each execution uses the current source path's direction (forward when
        absent). Resolution happens once at execution start; this method never
        changes the path or builder. Backward is rear-first travel in the same
        element order, without changing headings, transforms, or pose reset. An
        explicit backward override is invalid for holonomic drive types and is 
        rejected before pose reset or events; a saved tank-specific direction is
        simply ignored by those followers.

        Args:
            direction: forward or backward travel
        Returns:
            this command for chaining
        """
        
        self._follower.withTankDriveDirection(direction)
        return self
    
    def getCurrentRotationElementIndex(self) -> int:
        """
        Returns the current expanded rotation element index, or -1 without an
        active target
        
        Returns:
            current rotation element index, or -1 if none
        """
        return self._follower.getCurrentRotationElementIndex()
    
    def getCurrentTranslationElementIndex(self) -> int:
        """
        Returns the current expanded translation element index
        
        Returns:
            current translation element index
        """
        return self._follower.getCurrentTranslationElementIndex()
    
    def getRemainingPathDistanceMeters(self) -> float:
        """
        Returns the remaining translational distance in metres, or zero before
        initialization
        
        Returns:
            remaining path distance in metres, or zero if not yet initialized
        """
        return self._follower.getRemainingPathDistanceMeters()
    
    def initialize(self) -> None:
        try:
            self._follower.initialize()
        except Exception:
            self._follower.end(interrupted=True)
            raise
        
    def execute(self) -> None:
        try:
            self._follower.execute()
        except Exception:
            self._follower.end(interrupted=True)
            raise
    
    def is_finished(self) -> bool:
        return self._follower.isFinished()
    
    def end(self, interrupted: bool) -> None:
        self._follower.end(interrupted)
