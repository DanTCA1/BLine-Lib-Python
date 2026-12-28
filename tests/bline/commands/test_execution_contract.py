"""
V3 commands are not included in this test suite as robotpy does not yet support them.
"""

import math
from collections.abc import Callable
from dataclasses import dataclass

import pytest
from commands2 import CommandScheduler, Subsystem
from wpimath import ChassisVelocities, PIDController, Pose2d, Rotation2d

from bline.commands import FollowPathV2
from bline.following import DriveType, FollowerSession
from bline.path import DefaultGlobalConstraints, DriveDirection, Path, TranslationTarget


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
