import math

import pytest
from wpimath import angleModulus
from wpimath.controller import PIDController
from wpimath.geometry import Pose2d, Rotation2d, Translation2d, Twist2d
from wpimath.kinematics import ChassisSpeeds as ChassisVelocities

from bline.following import DriveType, Follower, FollowerSession, TankController
from bline.path import (
    DefaultGlobalConstraints,
    DriveDirection,
    Path,
    PathConstraints,
    RotationTarget,
    TranslationTarget,
    Waypoint,
)


class CountingPID(PIDController):
    resets: int = 0
    
    def __init__(self) -> None:
        super().__init__(2, 0.1, 0.01)

    def reset(self) -> None:
        self.resets += 1
        super().reset()

def noEvents():
    class NoEvents(FollowerSession.EventRun):
        def enqueue(self, key: str) -> None:
            pass
        def cancel(self) -> None:
            pass
    
    return NoEvents()

def constraints() -> PathConstraints:
    return PathConstraints(
        maxVelocityMetersPerSec=3.5,
        maxAccelerationMetersPerSec2=2.0,
        maxVelocityDegPerSec=math.degrees(2.5),
        maxAccelerationDegPerSec2=math.degrees(4.0),
        endTranslationToleranceMeters=0.08,
        endRotationToleranceDeg=2
    )

class Rig:
    pose: Pose2d
    output: ChassisVelocities
    seconds: float
    
    def __init__(self, pose: Pose2d) -> None:
        self.pose = pose
        self.output = ChassisVelocities()
        self.seconds = 0.0
    
    def getPose(self) -> Pose2d:
        return self.pose

    def setPose(self, pose: Pose2d) -> None:
        self.pose = pose

    def getRobotRelativeSpeeds(self) -> ChassisVelocities:
        return self.output
    
    def setRobotRelativeSpeeds(self, speeds: ChassisVelocities) -> None:
        self.output = speeds
    
    def follower(self, path: Path) -> Follower:
        Follower.setTimestampSupplier(lambda: self.seconds)
        return Follower(
            path,
            FollowerSession.Config(
                DriveType.TANK,
                self.getPose,
                self.setPose,
                self.getRobotRelativeSpeeds,
                self.setRobotRelativeSpeeds,
                PIDController(1.3, 0.0, 0.0),
                PIDController(2.0, 0.0, 0.25),
                PIDController(0.5, 0.0, 0.0)
            ),
            lambda: False,
            noEvents
        )
    
    def step(self, follower: Follower) -> None:
        previous: ChassisVelocities = self.output
        self.seconds += 0.02
        follower.execute()
        self.pose = self.pose.exp(Twist2d(
            (previous.vx + self.output.vx) * 0.01,
            0,
            (previous.omega + self.output.omega) * 0.01,
        ))

@pytest.fixture(autouse=True)
def setup_and_teardown():
    Path.setDefaultGlobalConstraints(DefaultGlobalConstraints(
        3.5,
        2.0,
        math.degrees(2.5),
        math.degrees(4.0),
        0.08,
        2,
        0.3
    ))
    
    yield
    
    Follower.setTimestampSupplier(None)

@pytest.mark.parametrize("direction", [member for member in DriveDirection])
def testTravelsInTheSelectedDirectionThenStopsAndAlignsTheFinalBodyHeading(
    direction
):
    rig = Rig(Pose2d(
        0.0,
        0.0,
        Rotation2d(math.pi if direction == DriveDirection.BACKWARD else 0.0)
    ))
    follower = rig.follower(Path(
        [Waypoint.fromPose(Pose2d(3.0, 0.0, Rotation2d.fromDegrees(90)))],
        constraints()
    ))
    follower.withTankDriveDirection(direction)
    follower.initialize()
    for _ in range(2000):
        if follower.isFinished():
            break
        
        rig.step(follower)
        assert rig.output.vy == 0.0
        assert (
            rig.output.vx >= -1e-8
            if direction == DriveDirection.FORWARD
            else rig.output.vx <= 1e-8
        )
    
    assert follower.isFinished(), "Stopped endpoint must finish in 40 simulated seconds"
    assert rig.pose.translation().distance(Translation2d(3.0, 0.0)) < 0.08
    assert rig.pose.rotation().degrees() == pytest.approx(90.0, abs=2.0)
    follower.end(False)
    assert rig.output.vx == pytest.approx(0.0)
    assert rig.output.omega == pytest.approx(0.0)

def testForwardSpeedRequestIsScaledByTheCosineOfTheHeadingError():
    controller = TankController(ChassisVelocities())
    facingForward = Pose2d()
    
    aligned = controller.target(
        2,
        0,
        facingForward,
        False,
        None,
        0.05,
        DriveDirection.FORWARD
    )
    assert aligned.forward == pytest.approx(2.0)
    assert aligned.heading == pytest.approx(0.0)
    
    sixtyOff = controller.target(
        2 * math.cos(math.pi / 3),
        2 * math.sin(math.pi / 3),
        facingForward,
        False,
        None,
        0.05,
        DriveDirection.FORWARD
    )
    assert (
        sixtyOff.forward == pytest.approx(1.0)
    ), "2 m/s requested 60 degrees off the heading is 2 cos(60) = 1 m/s"
    assert sixtyOff.heading == pytest.approx(math.pi / 3)
    assert sixtyOff.steer
    
    perpendicular = controller.target(
        0,
        2,
        facingForward,
        False,
        None,
        0.05,
        DriveDirection.FORWARD
    )
    assert (
        perpendicular.forward == pytest.approx(0)
    ), "A request 90 degrees off pivots in place"
    assert perpendicular.steer
    
    behind = controller.target(
        -2,
        0,
        facingForward,
        False,
        None,
        0.05,
        DriveDirection.FORWARD
    )
    assert (
        behind.forward == pytest.approx(0.0)
    ), "A request behind the robot never drives it backward in FORWARD travel"
    assert abs(behind.heading) == pytest.approx(math.pi)
    assert behind.steer
    
    facingBackward = Pose2d(0.0, 0.0, Rotation2d(math.pi))
    backwardAligned = controller.target(
        2,
        0,
        facingBackward,
        False,
        None,
        0.05,
        DriveDirection.BACKWARD
    )
    assert backwardAligned.forward == pytest.approx(-2.0)
    
    backwardSixtyOff = controller.target(
        2 * math.cos(math.pi / 3),
        2 * math.sin(math.pi / 3),
        facingBackward,
        False,
        None,
        0.05,
        DriveDirection.BACKWARD
    )
    assert (
        backwardSixtyOff.forward == pytest.approx(-1)
    ), "BACKWARD travel scales the same way, with the sign reversed"

def testDoesNotDriveForwardWhileFacingMoreThanNinetyDegreesFromTheRequestedDirection():
    rig = Rig(Pose2d(0.0, 0.0, Rotation2d.fromDegrees(180)))
    follower = rig.follower(Path(
        [Waypoint.fromPose(Pose2d(3.0, 0.0, Rotation2d()))],
        constraints()
    ))
    follower.initialize()
    sawTurnInPlace = False
    for _ in range(3000):
        if follower.isFinished():
            break
        
        errorBefore = abs(angleModulus(0 - rig.pose.rotation().radians()))
        rig.step(follower)
        if errorBefore > math.pi / 2 + 1e-3:
            sawTurnInPlace = True
            assert (
                rig.output.vx == pytest.approx(0.0)
            ), "Must not drive forward while facing away from the path"
        
    assert sawTurnInPlace, "The robot starts facing away from the path"
    assert follower.isFinished(), "The path must still complete"
    assert rig.pose.translation().distance(Translation2d(3.0, 0.0)) <= 0.08
    follower.end(False)

def testIntermediateHeadingsDoNotSteerTankAndRollingExitDoesNotStopForFinalHeading():
    rig = Rig(Pose2d())
    path = Path(
        [
            TranslationTarget(Translation2d()),
            RotationTarget(Rotation2d.fromDegrees(150), 0.5),
            Waypoint.fromPose(Pose2d(3.0, 0.0, Rotation2d.fromDegrees(90.0)))
        ],
        constraints().setMinVelocityMetersPerSec(1)
    )
    follower = rig.follower(path)
    follower.initialize()
    for _ in range(500):
        if follower.isFinished():
            break
        
        rig.step(follower)
        assert (
            rig.output.omega == pytest.approx(0.0)
        ), "Authored intermediate/final heading must not steer a rolling tank path"
    
    assert follower.isFinished()
    assert rig.output.vx >= 1.0 - 1e-8
    speed = rig.output.vx
    follower.end(False)
    assert speed == rig.output.vx
    follower.end(True)
    assert rig.output.vx == 0.0

@pytest.mark.parametrize("degrees", [30, 90, 150, 180])
def testSharpForwardTurnsStayBoundedWithoutReversingAndCanBeCanceled(
    degrees
):
    rig = Rig(Pose2d())
    angle = math.radians(degrees)
    end = Pose2d(2 + 5 * math.cos(angle), 5 * math.sin(angle), Rotation2d(angle))
    path = Path(
        [
            TranslationTarget(Translation2d()),
            TranslationTarget(Translation2d(2.0, 0.0), 0.3),
            Waypoint.fromPose(end)
        ],
        constraints()
    )
    
    follower = rig.follower(path)
    follower.initialize()
    for _ in range(3000):
        if follower.isFinished():
            break
        
        previous = rig.output
        # Arrival is a positional handoff: translation stops immediately
        # (see TankController.limit), so the joint acceleration bound below
        # applies to the approach, not to the arrival step.
        arriving = rig.pose.translation().distance(end.translation()) <= 0.08
        rig.step(follower)
        assert rig.output.vx >= -1e-8
        assert rig.output.vx <= 3.5 + 1e-8
        assert rig.output.vy == 0.0
        assert abs(rig.output.omega) <= 2.5 + 1e-8
        assert abs(rig.output.omega - previous.omega) <= 4.0 * 0.02 + 1e-8
        a = (rig.output.vx - previous.vx) / 0.02
        sample = 0
        while (not arriving and sample <= 10):
            f = sample / 10.0
            v = previous.vx + (rig.output.vx - previous.vx) * f
            w = previous.omega + (rig.output.omega - previous.omega) * f
            assert math.hypot(a, v * w) <= 2.0 + 1e-7
            sample += 1

    # The local joint objective can remain in a saturated turn, so completion
    # is not promised for every bend. Tank forward speed is scaled by the heading
    # error, which lets most of these paths arrive, but nothing here relies on
    # that: do not add hidden steering priority just to make this integration case
    # finish.
    if follower.isFinished():
        assert rig.pose.translation().distance(end.translation()) <= 0.08
    
    assert rig.pose.translation().norm() > 0.5, "Must actually execute the path"
    follower.end(True)
    assert rig.output.vx == 0.0
    assert rig.output.omega == 0.0

@pytest.mark.parametrize("direction", [member for member in DriveDirection])
def testRollingExitPreservesTheRobotRelativeCommandWhileTurning(
    direction
):
    rig = Rig(Pose2d(
        0.0,
        0.0,
        Rotation2d(math.pi if direction == DriveDirection.BACKWARD else 0.0)
    ))
    path = Path(
        [TranslationTarget.fromXY(2.0, 1.0)],
        constraints().setMinVelocityMetersPerSec(0.8)
    )
    follower = rig.follower(path)
    follower.withTankDriveDirection(direction)
    follower.initialize()
    incoming = rig.output
    for _ in range(2000):
        if follower.isFinished():
            break
        
        incoming = rig.output
        rig.step(follower)
        assert (
            rig.output.vy == 0.0
        ), "Tank cannot command sideways motion, including at completion"
    
    assert follower.isFinished()
    assert (
        abs(incoming.omega) > 0.01
    ), "Exercise a rolling exit while still turning"
    assert incoming.vx == rig.output.vx
    assert incoming.omega == rig.output.omega
    follower.end(False)
    assert incoming.vx == rig.output.vx
    assert incoming.omega == rig.output.omega
    follower.end(True)
    assert rig.output.vx == 0.0
    assert rig.output.omega == 0.0

@pytest.mark.parametrize("driveType", [member for member in DriveType])
def testArrivalUsesPoseToleranceWithoutWaitingForMeasuredSpeedOrResettingPidState(
    driveType
):
    rig = Rig(Pose2d())
    translation = CountingPID()
    rotation = CountingPID()
    crossTrack = CountingPID()
    Follower.setTimestampSupplier(lambda: rig.seconds)
    
    follower = Follower(
        Path([Waypoint.fromPose(Pose2d(2.0, 0.0, Rotation2d.fromDegrees(90)))]),
        FollowerSession.Config(
            driveType,
            rig.getPose,
            rig.setPose,
            lambda: ChassisVelocities(0.4, 0.0, 0.3),
            rig.setRobotRelativeSpeeds,
            translation,
            rotation,
            crossTrack
        ),
        None,
        noEvents
    )
    follower.initialize()
    rig.seconds += 0.02
    follower.execute()
    rig.pose = Pose2d(2.0, 0.0, Rotation2d())
    rig.seconds += 0.02
    follower.execute()
    
    assert (
        rig.output.vx == 0
    ), "Arrival must stop translation even with a nonzero measured velocity"
    assert (
        rig.output.omega > 0
    ), "Final heading control begins immediately"
    assert (
        not follower.isFinished()
    ), "The final heading still matters for a stopping path"
    assert translation.resets == 1
    assert translation.resets == 1
    assert crossTrack.resets == 1
    
    rig.pose = Pose2d(2.0, 0.0, Rotation2d.fromDegrees(90))
    rig.seconds += 0.02
    follower.execute()
    assert (
        follower.isFinished()
    ), "Pose tolerances complete every drivetrain despite sensor velocity"
    assert rig.output.vx == 0
    assert rig.output.omega == 0
    follower.end(False)
    follower.initialize()
    assert (
        translation.resets == 2
    ), "Reusing the command must reset all controllers"
    assert rotation.resets == 2
    assert crossTrack.resets == 2
    follower.end(True)
