"""
V3 commands are not included in this test suite as robotpy does not yet support them.
"""

import math
from collections.abc import Callable
from dataclasses import dataclass

import commands2
import pytest
from commands2 import CommandScheduler, Subsystem
from telemetry import (
    DiscardTelemetryBackend,
    MockTelemetryBackend,
    TelemetryRegistry,
    TelemetryTable,
)
from wpilib import EventLoop
from wpimath import ChassisVelocities, PIDController, Pose2d, Rotation2d

from bline.commands import FollowPathV2
from bline.field import FlippingUtil
from bline.following import DriveType, FollowerSession
from bline.path import (
    DefaultGlobalConstraints,
    DriveDirection,
    EventTrigger,
    Path,
    PathConstraints,
    RotationTarget,
    TranslationTarget,
    Waypoint,
)


class Robot:
    def __init__(self) -> None:
        self.subsystem = Subsystem()
        self.pose = Pose2d()
        self.output = ChassisVelocities()
        self.resets = 0

    def reset(self, value: Pose2d) -> None:
        self.resets += 1
        self.pose = value


@dataclass
class Env:
    time: float = 0.0

    def step(self, dt: float = 0.02) -> None:
        self.time += dt


@pytest.fixture
def env():
    state = Env(0.0)
    Path.setDefaultGlobalConstraints(
        DefaultGlobalConstraints(4, 4, 720, 1440, 0.05, 2, 0.2)
    )
    FollowerSession.setTimestampSupplier(lambda: state.time)
    FollowPathV2.clearPendingEventTriggers()

    yield state

    CommandScheduler.get_instance().cancel_all()
    FollowPathV2.clearPendingEventTriggers()
    FollowerSession.setTimestampSupplier(None)
    FollowerSession.setFloatLoggingConsumer(lambda _: None)


# def v3(robot: Robot, drive_type: DriveType = DriveType.SWERVE): ...

def v2(robot: Robot, drive_type: DriveType = DriveType.SWERVE) -> FollowPathV2.Builder:
    return FollowPathV2.Builder(
        drive_type,
        robot.subsystem,
        lambda: robot.pose,
        robot.reset,
        ChassisVelocities,
        lambda value: setattr(robot, "output", value),
        PIDController(3, 0, 0),
        PIDController(3, 0, 0),
        PIDController(1, 0, 0),
    )

@dataclass
class Run:
    start: Callable[[], None]
    step: Callable[[], None]
    stop: Callable[[], None]

# def run_v3(): ...

def run_v2(command: FollowPathV2, env: Env) -> Run:
    def start() -> None:
        command.initialize()

    def step() -> None:
        env.step(0.02)
        command.execute()

    def stop() -> None:
        command.end(True)

    return Run(start, step, stop)

@pytest.mark.parametrize("commandsV3", [False]) #, True])
def testSavedTankDirectionIsSnapshottedPerRunWithCommandLocalOverridesInBothFrameworks(
    env,
    commandsV3
):
    robot = Robot()
    path = Path([TranslationTarget.fromXY(3, 0)])
    
    builderV2 = v2(robot, DriveType.TANK)
    # builderV3 = v3(robot, DriveType.TANK)
    
    inherited = (
        # run_v3(builderV3.build(path), env)
        # if commandsV3
        # else 
        run_v2(builderV2.build(path), env)
    )
    backward = (
        # run_v3(builderV3.build(path).withTankDriveDirection(DriveDirection.BACKWARD), env)
        # if commandsV3
        # else
        run_v2(builderV2.build(path).withTankDriveDirection(DriveDirection.BACKWARD), env)
    )
    forward = (
        # run_v3(builderV3.build(path).withTankDriveDirection(DriveDirection.FORWARD), env)
        # if commandsV3
        # else
        run_v2(builderV2.build(path).withTankDriveDirection(DriveDirection.FORWARD), env)
    )
    laterBuild = (
        # run_v3(builderV3.build(path), env)
        # if commandsV3
        # else
        run_v2(builderV2.build(path), env)
    )
    
    # Tank forward speed is scaled by heading alignment, so each run starts already facing its
    # travel direction: +x for Forward, -x (back toward the target) for Backward.
    facingTarget = Pose2d()
    backToTarget = Pose2d(0, 0, Rotation2d(math.pi))
    
    assert DriveDirection.FORWARD == path.getTankDriveDirection()
    
    robot.pose = facingTarget
    inherited.start()
    inherited.step()
    assert robot.output.vx > 0, "Missing direction defaults to Forward"
    
    path.setTankDriveDirection(DriveDirection.BACKWARD)
    inherited.step()
    assert robot.output.vx > 0, "Changing the source cannot alter an active execution"
    
    inherited.stop()
    robot.pose = backToTarget
    inherited.start()
    inherited.step()
    assert robot.output.vx < 0, "The same command picks up source changes on its next run"
    
    inherited.stop()
    robot.pose = facingTarget
    forward.start()
    forward.step()
    assert robot.output.vx > 0, "An explicit Forward overrides a saved Backward"
    
    forward.stop()
    assert DriveDirection.BACKWARD == path.getTankDriveDirection()
    
    path.setTankDriveDirection(DriveDirection.FORWARD)
    robot.pose = backToTarget
    backward.start()
    backward.step()
    assert robot.output.vx < 0, "An explicit Backward overrides a saved Forward"
    
    backward.stop()
    assert DriveDirection.FORWARD == path.getTankDriveDirection()
    
    robot.pose = facingTarget
    laterBuild.start()
    laterBuild.step()
    assert robot.output.vx > 0, "Overrides must not reconfigure the builder or another command"
    laterBuild.stop()

@pytest.mark.parametrize("driveType", [DriveType.SWERVE, DriveType.MECANUM])
@pytest.mark.parametrize("commandsV3", [False]) #, True])
def testHolonomicFollowersIgnoreSavedTankDirectionButRejectExplicitBackwardBeforeReset(
    env,
    driveType,
    commandsV3
):
    robot = Robot()
    path = Path(
        [Waypoint.fromPose(Pose2d()), TranslationTarget.fromXY(3, 0)]
    ).setTankDriveDirection(DriveDirection.BACKWARD)
    saved = (
        # run_v3(v3(robot, driveType).build(path).withPoseReset(), env)
        # if commandsV3
        # else
        run_v2(v2(robot, driveType).build(path).withPoseReset(), env)
    )
    saved.start()
    saved.step()
    assert robot.output.vx > 0
    assert 1 == robot.resets
    saved.stop()
    
    explicit = (
        # run_v3(v3(robot, type).build(
        #     path
        # ).withPoseReset().withTankDriveDirection(DriveDirection.Backward), env)
        # if commandsV3
        # else
        run_v2(v2(robot, driveType).build(
            path
        ).withPoseReset().withTankDriveDirection(DriveDirection.BACKWARD), env)
    )
    explicit.start()
    explicit.step()
    
    assert robot.output.vx == 0
    assert 1 == robot.resets, "Invalid overrides must fail before resetting pose"
    explicit.stop()
    
def testV2EventsDispatchWhileCustomButtonLoopIsActiveAndOutliveTheFollower(env):
    schedulerV2 = CommandScheduler.get_instance()
    originalLoop = schedulerV2.get_active_button_loop()
    customLoop = EventLoop()
    
    events = 0
    robot = Robot()
    
    class EventCommand(commands2.Command):
        def initialize(self) -> None:
            nonlocal events
            events += 1
        
        def runs_when_disabled(self) -> bool:
            return True
    
    event = EventCommand()
    FollowPathV2.registerEventTrigger("custom-loop", event)
    
    follower = v2(robot, DriveType.SWERVE).build(Path([
        EventTrigger(0, "custom-loop"),
        TranslationTarget.fromXY(2, 0)
    ]))
    
    try:
        schedulerV2.set_active_button_loop(customLoop)
        follower.initialize()
        env.step(0.02)
        follower.execute()
        assert events == 0
        
        schedulerV2.run()
        assert events == 1
        assert schedulerV2.is_scheduled(event)
        
        robot.pose = Pose2d(2, 0, Rotation2d())
        env.step(0.02)
        follower.execute()
        assert follower.is_finished()
        
        follower.end(False)
        assert schedulerV2.is_scheduled(event)
        
        schedulerV2.set_active_button_loop(originalLoop)
        schedulerV2.run()
        assert events == 1, "Switching button loops must not replay events"
    finally:
        follower.end(True)
        schedulerV2.cancel(event)
        schedulerV2.set_active_button_loop(originalLoop)

# def testFinalEventRunsAfterV3FollowerAndItsParentComplete(env): ...

# def testCancellationDropsOnlyTheCancelledExecutionsPendingEvents(env): ...

# def testGlobalCleanupInsideAnEventAlsoClearsTheRestOfThatPoll(env): ...

def testPerCommandOptionsAndDynamicFlipDoNotLeakOrAccumulate(env):
    robot = Robot()
    flip = {"flip": True}
    samples = 0
    
    path = Path([
        Waypoint.fromXY(1, 2, Rotation2d.from_degrees(30)),
        TranslationTarget.fromXY(3, 2)
    ])
    
    def flipMethod() -> bool:
        nonlocal samples
        samples += 1
        return flip["flip"]
    
    builder = v2(robot).withShouldFlip(flipMethod)
    reset = builder.build(path).withPoseReset().withShouldMirror(lambda: True)
    plain = builder.build(path).withShouldFlip(lambda: False)
    
    reset.initialize()
    firstReset = robot.pose
    reset.end(True)
    reset.initialize()
    assert firstReset == robot.pose, "Repeated execution must not apply another reflection"
    
    reset.end(True)
    flip.update({"flip": False})
    reset.initialize()
    assert robot.pose.x == pytest.approx(1.0)
    assert FlippingUtil.fieldSizeY - 2 == pytest.approx(robot.pose.y)
    reset.end(True)
    
    resets = robot.resets
    plain.initialize()
    assert resets == robot.resets, "Pose reset is enabled per command, never inherited by the builder"
    assert samples == 3, "Policies are sampled once per execution and overrides replace the default"
    assert not path.isFlipped()
    assert not path.isMirrored()
    plain.end(True)

def testMutatedPathIsValidatedAtExecutionAndCanBeRepairedAndReused(env):
    robot = Robot()
    path = Path([
        TranslationTarget.fromXY(0, 0),
        TranslationTarget.fromXY(2, 0)
    ])
    command = v2(robot).build(path).withPoseReset()
    path.setElement(1, RotationTarget(Rotation2d(), 0.5))
    
    command.initialize()
    command.execute()
    assert command.is_finished()
    assert robot.resets == 0, "Invalid paths must not reset odometry"
    assert robot.output.vx == 0
    
    command.end(True)
    # skipped checks for translationTarget of waypoint being None,
    # as typechecker forbids it
    path.setElement(1, TranslationTarget.fromXY(4, 0))
    command.initialize()
    env.step(0.02)
    command.execute()
    assert not command.is_finished()
    assert command.getRemainingPathDistanceMeters() == pytest.approx(4.0)
    assert 1 == robot.resets
    command.end(True)

@pytest.mark.parametrize("acceleration", [-1, 0, float("nan"), float("inf")])
def testInvalidResolvedLimitsCannotResetPoseOrFireEvents(
    env,
    acceleration
):
    robot = Robot()
    events = 0
    def incrementEvents() -> None:
        nonlocal events
        events += 1
    FollowPathV2.registerEventTrigger("invalid-limits", incrementEvents)
    path = Path(
        [
            TranslationTarget.fromXY(0, 0),
            EventTrigger(0, "invalid-limits"),
            TranslationTarget.fromXY(2, 0)
        ],
        PathConstraints().setMaxAccelerationMetersPerSec2(acceleration)
    )
    
    command = v2(robot).build(path).withPoseReset()
    command.initialize()
    env.step(0.02)
    command.execute()
    CommandScheduler.get_instance().run()
    assert command.is_finished()
    assert robot.resets == 0
    assert events == 0
    assert robot.output.vx == 0
    command.end(True)
    
def testSingleWaypointInterpolatesItsEndingHeadingFromTheMeasuredStart(env):
    robot = Robot()
    samples: dict[str, float] = {}
    def sampleConsumer(value: tuple[str, float]) -> None:
        nonlocal samples
        samples[value[0]] = value[1]
    FollowerSession.setFloatLoggingConsumer(sampleConsumer)
    
    command = v2(robot).build(Path([
        Waypoint.fromPose(Pose2d(2, 0, Rotation2d.from_degrees(90)))
    ]))
    
    command.initialize()
    env.step(0.02)
    command.execute()
    assert samples["FollowPath/targetRotationDeg"] == pytest.approx(0.0)
    
    robot.pose = Pose2d(1, 0, Rotation2d.from_degrees(90))
    env.step(0.02)
    command.execute()
    assert samples["FollowPath/targetRotationDeg"] == pytest.approx(45.0)
    command.end(True)

def testShortPathSkipsResetAndUsesMeasuredPoseForLeadingEventAndRotation(env):
    robot = Robot()
    robot.pose = Pose2d(4, 2, Rotation2d())
    events = 0
    
    def incrementEvents() -> None:
        nonlocal events
        events += 1
        
    FollowPathV2.registerEventTrigger("ghost-start", incrementEvents)
    path = Path([
        EventTrigger(0, "ghost-start"),
        RotationTarget(Rotation2d.from_degrees(90), 0.5),
        TranslationTarget.fromXY(6, 2)
    ])
    
    command = v2(robot).build(path).withPoseReset()
    command.initialize()
    env.step(0.02)
    command.execute()
    CommandScheduler.get_instance().run()
    assert robot.resets == 0
    assert command.getRemainingPathDistanceMeters() == pytest.approx(2.0)
    assert events == 1
    assert len(path.getPathElements()) == 3, "Execution origin must not be appended to the authored path"
    command.end(True)

def testTelemetryMigratesExistingSignalsWithoutTakingOverLegacyCallbacksOrLaterCommands(env):
    robot = Robot()
    backend = MockTelemetryBackend()
    TelemetryRegistry.register_backend("", backend)
    table = TelemetryRegistry.get_table("")
    
    try:
        legacy: dict[str, float] = {}
        def legacyConsumer(value: tuple[str, float]) -> None:
            nonlocal legacy
            legacy[value[0]] = value[1]
        
        FollowerSession.setFloatLoggingConsumer(legacyConsumer)
        builder = v2(robot).withTelemetry(table)
        path = Path([
            Waypoint.fromPose(Pose2d()),
            Waypoint.fromPose(Pose2d(2, 0, Rotation2d.from_degrees(90)))
        ])
        logged = builder.build(path)
        silent = builder.withTelemetry(None).build(path)
        
        logged.initialize()
        env.step(0.02)
        logged.execute()
        assert robot.output.omega == pytest.approx(
            backend.get_last_value("FollowPath/outputOmegaRadPerSec")
        )
        assert (
            legacy["FollowPath/remainingPathDistanceMeters"]
            == backend.get_last_value("FollowPath/remainingPathDistanceMeters")
        )
        assert (
            backend.get_last_action("FollowPath/pathTranslations") is not None
        ), "Structured geometry must reach the new backend"
        assert backend.get_last_action("FollowPath/closestPoint") is not None
        
        logged.end(True)
        backend.clear()
        silent.initialize()
        env.step(0.02)
        silent.execute()
        assert (
            backend.get_actions() == []
        ), "Builder changes only affect subsequently built commands"
        assert (
            legacy["FollowPath/remainingPathDistanceMeters"] == pytest.approx(2)
        )
        silent.end(True)

    finally:
        TelemetryRegistry.register_backend("", DiscardTelemetryBackend())
