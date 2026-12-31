import math

import pytest
from commands2 import CommandScheduler, Subsystem
from wpimath.controller import PIDController
from wpimath.geometry import Pose2d, Rotation2d, Translation2d
from wpimath.kinematics import ChassisSpeeds as ChassisVelocities

from bline.commands import FollowPathV2
from bline.field import FlippingUtil
from bline.following import DriveType
from bline.path import (
    DefaultGlobalConstraints,
    EventTrigger,
    HandoffMode,
    Path,
    PathConstraints,
    RangedConstraint,
    RotationTarget,
    TranslationTarget,
    Waypoint,
)


class MutableRobot:
    pose: Pose2d = Pose2d()
    robotRelativeSpeeds: ChassisVelocities = ChassisVelocities()
    timestampSeconds = 0.0
    
    def __init__(self, pose: Pose2d) -> None:
        self.pose = pose
    
    def getPose(self) -> Pose2d:
        return self.pose

    def setPose(self, pose: Pose2d) -> None:
        self.pose = pose

    def getRobotRelativeSpeeds(self) -> ChassisVelocities:
        return self.robotRelativeSpeeds
    
    def setRobotRelativeSpeeds(self, speeds: ChassisVelocities) -> None:
        self.robotRelativeSpeeds = speeds
    
    def getTimestampSeconds(self) -> float:
        return self.timestampSeconds

    def advanceTime(self, deltaSeconds: float) -> None:
        self.timestampSeconds += deltaSeconds

class SubsystemTest(Subsystem): ...

def createCrossTrackCommand(
    path: Path,
    robot,
    crossTrack: PIDController
) -> FollowPathV2:
    return FollowPathV2.Builder(
        DriveType.SWERVE,
        SubsystemTest(),
        robot.getPose,
        robot.setPose,
        robot.getRobotRelativeSpeeds,
        robot.setRobotRelativeSpeeds,
        PIDController(0.0, 0.0, 0.0),
        PIDController(0.0, 0.0, 0.0),
        crossTrack
    ).build(path)

def createCommand(
    path: Path,
    robot,
    useTRatioBasedTranslationHandoffs: bool = False
) -> FollowPathV2:
    command: FollowPathV2 = FollowPathV2.Builder(
        DriveType.SWERVE,
        SubsystemTest(),
        robot.getPose,
        robot.setPose,
        robot.getRobotRelativeSpeeds,
        robot.setRobotRelativeSpeeds,
        PIDController(5.0, 0.0, 0.0),
        PIDController(5.0, 0.0, 0.0),
        PIDController(5.0, 0.0, 0.0)
    ).build(path)
    
    path.setHandoffMode(
        HandoffMode.PROGRESS
        if useTRatioBasedTranslationHandoffs
        else HandoffMode.RADIUS
    )
    
    return command

def createDegenerateRotationPath(targetDegrees: float):
    return Path([
        TranslationTarget(Translation2d()),
        RotationTarget(Rotation2d.fromDegrees(targetDegrees), 1.0),
        TranslationTarget(Translation2d())
    ])

def newEventKey(prefix: str) -> str:
    global EVENT_KEY_COUNTER
    EVENT_KEY_COUNTER += 1
    return f"{prefix}-{EVENT_KEY_COUNTER}"

def runExecute(command: FollowPathV2, robot) -> None:
    robot.advanceTime(0.02)
    command.execute()
    CommandScheduler.getInstance().run()

EVENT_KEY_COUNTER = 0
TEST_GLOBAL_CONSTRAINTS = DefaultGlobalConstraints(
    4.0,
    4.0,
    720.0,
    1440.0,
    0.05,
    2.0,
    0.20
)

@pytest.fixture
def robot() -> MutableRobot:
    robot = MutableRobot(Pose2d())
    FollowPathV2.setTimestampSupplier(robot.getTimestampSeconds)
    return robot

@pytest.fixture(autouse=True)
def setup_and_teardown():
    Path.setDefaultGlobalConstraints(TEST_GLOBAL_CONSTRAINTS)
    FollowPathV2.setPoseLoggingConsumer(lambda value: None)
    FollowPathV2.setFloatLoggingConsumer(lambda value: None)
    FollowPathV2.setBooleanLoggingConsumer(lambda value: None)
    FollowPathV2.setTranslationListLoggingConsumer(lambda value: None)
    FollowPathV2.clearRotationOverride()

    yield

    FollowPathV2.setTimestampSupplier(None)
    FollowPathV2.setPoseLoggingConsumer(lambda value: None)
    FollowPathV2.setFloatLoggingConsumer(lambda value: None)
    FollowPathV2.setBooleanLoggingConsumer(lambda value: None)
    FollowPathV2.setTranslationListLoggingConsumer(lambda value: None)
    FollowPathV2.clearRotationOverride()

def testRotationLooksAheadToNextSegmentWhenCurrentSegmentHasNoRotationTargets(robot):
    path = Path([
        TranslationTarget(Translation2d(0.0, 0.0)),
        TranslationTarget(Translation2d(1.0, 0.0)),
        RotationTarget(Rotation2d.fromDegrees(90), 0.5),
        TranslationTarget(Translation2d(2.0, 0.0))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    
    assert (
        command.getCurrentTranslationElementIndex() == 1
    ), "Expected handoff to second translation target"
    assert (
        command.getCurrentRotationElementIndex() == 2
    ), "Expected lookahead to the next available rotation target"

def testRotationLooksAheadAcrossMultipleSegmentsWhenNeeded(robot):
    path = Path([
        TranslationTarget(Translation2d(0.0, 0.0)),
        TranslationTarget(Translation2d(1.0, 0.0)),
        TranslationTarget(Translation2d(2.0, 0.0)),
        RotationTarget(Rotation2d.fromDegrees(180), 0.5),
        TranslationTarget(Translation2d(3.0, 0.0))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    
    assert (
        command.getCurrentTranslationElementIndex() == 1
    ), "Expected handoff to current segment endpoint"
    assert (
        command.getCurrentRotationElementIndex() == 3
    ), "Expected lookahead to later-segment rotation target"

def testZeroLengthSegmentUsesHighestTRatioRotationAndCanFinish(robot):
    path = Path([
        TranslationTarget(Translation2d(0.0, 0.0)),
        RotationTarget(Rotation2d.fromDegrees(30.0), 0.2),
        RotationTarget(Rotation2d.fromDegrees(120.0), 0.9),
        TranslationTarget(Translation2d(0.0, 0.0))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    
    assert (
        command.getCurrentTranslationElementIndex() == 3
    ), "Expected immediate handoff through zero-length segment"
    assert (
        command.getCurrentRotationElementIndex() == 2
    ), "Expected highest tRatio rotation target to remain active"
    assert (
        not command.isFinished()
    ), "Should not finish until final rotation is reached"
    
    robot.setPose(Pose2d(Translation2d(), Rotation2d.fromDegrees(120.0)))
    runExecute(command, robot)
    
    assert (
        command.isFinished()
    ), "Should finish once final degenerate-segment rotation is achieved"

def testMultiWaypointPathStillFinishesNormally(robot):
    path = Path([
        Waypoint.fromPose(Pose2d(0.0, 0.0, Rotation2d.fromDegrees(0.0))),
        Waypoint.fromPose(Pose2d(1.0, 0.0, Rotation2d.fromDegrees(45.0))),
        Waypoint.fromPose(Pose2d(2.0, 1.0, Rotation2d.fromDegrees(90.0))),
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    
    runExecute(command, robot)
    robot.setPose(Pose2d(1.0, 0.0, Rotation2d.fromDegrees(45.0)))
    runExecute(command, robot)
    robot.setPose(Pose2d(2.0, 1.0, Rotation2d.fromDegrees(90.0)))
    runExecute(command, robot)
    runExecute(command, robot)
    
    assert (
        command.isFinished()
    ), "Expected multi-waypoint path to complete with end tolerances"

def testSingleTranslationTargetPathCanFinish(robot):
    robot.setPose(Pose2d(1.0, 2.0, Rotation2d.fromDegrees(15.0)))
    path = Path([
        TranslationTarget(Translation2d(1.0, 2.0))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    
    assert (
        command.getCurrentTranslationElementIndex() == 0
    ), "Single translation target path should remain on only translation target"
    assert (
        command.isFinished()
    ), "Single translation target path should finish when already at setpoint"

def testSingleWaypointPathCanFinish(robot):
    robot.setPose(Pose2d(1.0, 2.0, Rotation2d.fromDegrees(90.0)))
    path = Path([
        Waypoint.fromPose(Pose2d(1.0, 2.0, Rotation2d.fromDegrees(90.0)))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    
    assert (
        command.getCurrentTranslationElementIndex() == 1
    ), "Destination waypoint expands to its ending rotation and translation"
    assert (
        command.isFinished()
    ), "Single waypoint path should finish when translation and rotation are at setpoint"

def testTRatioHandoffStillAdvancesWhenRobotStartsInsideCurrentTargetRadius(robot):
    path = Path([
        TranslationTarget(Translation2d(0.0005, 0.0)),
        TranslationTarget(Translation2d(1.0, 0.0))
    ])
    
    command = createCommand(path, robot, True)
    command.initialize()
    runExecute(command, robot)
    
    assert (
        command.getCurrentTranslationElementIndex() == 1
    ), "t-ratio mode should still hand off when the robot already starts within the current target radius"

def testRemainingPathDistanceIsZeroBeforeInitialization(robot):
    path = Path([
        TranslationTarget(Translation2d(0.0, 0.0)),
        TranslationTarget(Translation2d(1.0, 0.0))
    ])
    
    command = createCommand(path, robot)
    
    assert (
        command.getRemainingPathDistanceMeters() == pytest.approx(0.0)
    ), "Distance getter should return 0.0 before command initialization"

def testRemainingPathDistanceDecreasesAsRobotProgresses(robot):
    path = Path([
        TranslationTarget(Translation2d(0.0, 0.0)),
        TranslationTarget(Translation2d(1.0, 0.0)),
        TranslationTarget(Translation2d(2.0, 0.0))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    
    runExecute(command, robot)
    firstDistance = command.getRemainingPathDistanceMeters()
    
    robot.setPose(Pose2d(1.0, 0.0, Rotation2d()))
    runExecute(command, robot)
    secondDistance = command.getRemainingPathDistanceMeters()
    
    robot.setPose(Pose2d(2.0, 0.0, Rotation2d()))
    runExecute(command, robot)
    finalDistance = command.getRemainingPathDistanceMeters()
    
    assert (
        firstDistance > secondDistance
    ), "Remaining distance should shrink as robot advances"
    assert (
        secondDistance > finalDistance
    ), "Remaining distance should continue shrinking near path end"
    assert (
        finalDistance == pytest.approx(0.0)
    ), "Remaining distance should be ~0 at final target"

def testRemainingPathDistanceIsZeroForInvalidPath(robot):
    invalidPath = Path([
        RotationTarget(Rotation2d.fromDegrees(45), 0.5)
    ])
    
    command = createCommand(invalidPath, robot)
    command.initialize()
    
    assert (
        command.getRemainingPathDistanceMeters() == pytest.approx(0.0)
    ), "Distance getter should return 0.0 when path is invalid"

def testEarlyHandoffDoesNotSkipTheUnfinishedRotationSchedule(robot):
    logs: dict[str, float] = {}
    
    def loggingConsumer(value: tuple[str, float]) -> None:
        nonlocal logs
        logs[value[0]] = value[1]
        
    FollowPathV2.setFloatLoggingConsumer(loggingConsumer)
    path = Path([
        Waypoint.fromPose(Pose2d()),
        Waypoint.fromPose(Pose2d(0.5, 0, Rotation2d.fromDegrees(90)), 0.3),
        Waypoint.fromPose(Pose2d(1.5, 0.0, Rotation2d.fromDegrees(180)))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    robot.setPose(Pose2d(0.199999, 0.0, Rotation2d()))
    runExecute(command, robot)
    
    before = logs["FollowPath/targetRotationDeg"]
    robot.setPose(Pose2d(0.200001, 0.0, Rotation2d()))
    runExecute(command, robot)
    after = logs["FollowPath/targetRotationDeg"]
    
    assert before == pytest.approx(36, rel=0.001)
    assert (
        after == pytest.approx(36, rel=0.001)
    ), "Early translation handoff must not jump to the 90 degree anchor"
    assert after - before < 0.001
    
    robot.setPose(Pose2d(0.1, 0.0, Rotation2d()))
    runExecute(command, robot)
    assert (
        logs["FollowPath/targetRotationDeg"] == pytest.approx(after)
    ), "A backward disturbance must not replay rotation progress"
    
    command.end(True)

def testCornerProjectionJoinPreservesTheOldHeadingAndThenReachesTheFinalHeading(robot):
    logs: dict[str, float] = {}
    
    def loggingConsumer(value: tuple[str, float]) -> None:
        nonlocal logs
        logs[value[0]] = value[1]
    
    FollowPathV2.setFloatLoggingConsumer(loggingConsumer)
    path = Path([
        Waypoint.fromPose(Pose2d()),
        Waypoint.fromPose(Pose2d(2, 0, Rotation2d.fromDegrees(90)), 0.7),
        Waypoint.fromPose(Pose2d(2, 2, Rotation2d.fromDegrees(180)))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    robot.setPose(Pose2d(1.6, 0.39, Rotation2d()))
    runExecute(command, robot)
    assert logs["FollowPath/targetRotationDeg"] == pytest.approx(72)
    
    robot.setPose(Pose2d(1.61, 0.4, Rotation2d()))
    runExecute(command, robot)
    assert (
        logs["FollowPath/targetRotationDeg"] == pytest.approx(72.45)
    ), "Switching the closer projection must keep the old calculation at the current pose"
    
    robot.setPose(Pose2d(2.0, 1.2, Rotation2d()))
    runExecute(command, robot)
    assert logs["FollowPath/targetRotationDeg"] == pytest.approx(126.225)
    
    robot.setPose(Pose2d(2.0, 2.0, Rotation2d()))
    runExecute(command, robot)
    assert abs(logs["FollowPath/targetRotationDeg"]) == pytest.approx(180.0)
    
    command.end(True)

def testRotationTargetPoseLoggingUsesTargetRotationAndNewKey(robot):
    logs: dict[str, Pose2d] = {}
    
    def loggingConsumer(value: tuple[str, Pose2d]) -> None:
        nonlocal logs
        logs[value[0]] = value[1]
    
    FollowPathV2.setPoseLoggingConsumer(loggingConsumer)
    path = Path([
        TranslationTarget(Translation2d()),
        RotationTarget(Rotation2d.fromDegrees(90), 0.5),
        TranslationTarget(Translation2d(2.0, 0.0))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    
    rotationTargetPoseLog = logs.get("FollowPath/rotationTargetPose")
    assert (
        rotationTargetPoseLog is not None
    ), "Expected FollowPath/rotationTargetPose log to be emitted"
    assert (
        rotationTargetPoseLog.rotation().degrees() == pytest.approx(90)
    ), "rotationTargetPose log should carry the rotation target's heading"
    assert (
        not "FollowPath/calculateRotationTargetTranslation" in logs
    ), "Old rotation target translation log key should no longer be emitted"

def testRadiusBasedTranslationHandoffRequiresDistanceToTarget(robot):
    path = Path([
        TranslationTarget.fromXY(0.0, 0.0, 0.20),
        TranslationTarget.fromXY(10.0, 0.0, 0.20),
        TranslationTarget.fromXY(20.0, 0.0, 0.20)
    ])
    
    command = createCommand(path, robot, False)
    command.initialize()
    
    runExecute(command, robot)
    assert (
        command.getCurrentTranslationElementIndex() == 1
    ), "Expected to hand off from first target to second"
    
    # Close in projected tRatio, but physically far from the target due to lateral offset.
    robot.setPose(Pose2d(9.9, 5.0, Rotation2d()))
    runExecute(command, robot)
    
    assert (
        command.getCurrentTranslationElementIndex() == 1
    ), "Radius-based handoff should not advance when outside handoff radius"

def testTRatioBasedTranslationHandoffUsesSegmentProgress(robot):
    path = Path([
        TranslationTarget.fromXY(0.0, 0.0, 0.20),
        TranslationTarget.fromXY(10.0, 0.0, 0.20),
        TranslationTarget.fromXY(20.0, 0.0, 0.20)
    ])
    
    command = createCommand(path, robot, True)
    command.initialize()
    
    runExecute(command, robot)
    assert (
        command.getCurrentTranslationElementIndex() == 1
    ), "Expected to hand off from first target to second"
    
    # Same pose as radius test: high projected progress but outside physical radius.
    robot.setPose(Pose2d(9.9, 5.0, Rotation2d()))
    runExecute(command, robot)
    
    assert (
        command.getCurrentTranslationElementIndex() == 2
    ), "t-ratio handoff should advance based on projected segment progress"

def testHandoffInheritanceIsResolvedPerRunAndSurvivesCopiesAndTransforms(robot):
    path = Path([
        TranslationTarget.fromXY(0, 0),
        TranslationTarget.fromXY(10, 0),
        TranslationTarget.fromXY(20, 0)
    ])
    
    command = createCommand(path, robot)
    path.clearHandoffMode()
    Path.setDefaultHandoffMode(HandoffMode.PROGRESS)
    try:
        command.initialize()
        
        # Changing project settings cannot change the behavior of an already-running path.
        Path.setDefaultHandoffMode(HandoffMode.RADIUS)
        Path.setDefaultGlobalConstraints(DefaultGlobalConstraints(
            4,
            4,
            720,
            1440,
            0.05,
            2,
            0
        ))
        
        robot.setPose(Pose2d(9.9, 5.0, Rotation2d()))
        runExecute(command, robot)
        assert command.getCurrentTranslationElementIndex() == 2
        command.end(True)
        
        # Next execution observes current defaults, unlike the preceding snapshot.
        robot.setPose(Pose2d())
        command.initialize()
        robot.setPose(Pose2d(9.9, 5.0, Rotation2d()))
        runExecute(command, robot)
        assert command.getCurrentTranslationElementIndex() == 1
        command.end(True)
        
        path.setHandoffMode(HandoffMode.PROGRESS)
        path.setElement(
            1,
            TranslationTarget.fromXY(10, 0, 0.2).withHandoffMode(HandoffMode.RADIUS)
        )
        path = path.copy().setFlipped(True).setFlipped(False)
        command = createCommand(path, robot, True)
        robot.setPose(Pose2d())
        command.initialize()
        robot.setPose(Pose2d(9.9, 5.0, Rotation2d()))
        runExecute(command, robot)
        assert (
            command.getCurrentTranslationElementIndex() == 1
        ), "Element override wins over path and project defaults"
        command.end(True)
    
    finally:
        Path.setDefaultHandoffMode(HandoffMode.RADIUS)
        Path.setDefaultGlobalConstraints(TEST_GLOBAL_CONSTRAINTS)

def testTranslationAndRotationMustBothBeSatisfiedToFinish(robot):
    robot.setPose(Pose2d(1.0, 2.0, Rotation2d()))
    path = Path([
        Waypoint.fromPose(Pose2d(1.0, 2.0, Rotation2d.fromDegrees(90.0)))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    
    assert (
        not command.isFinished()
    ), "Should not finish when rotation is outside end tolerance"
    
    robot.setPose(Pose2d(1.0, 2.0, Rotation2d.fromDegrees(90.0)))
    runExecute(command, robot)
    assert (
        command.isFinished()
    ), "Should finish when both translation and rotation are at setpoint"

def testNotFinishedWhenTranslationErrorRemainsEvenIfRotationMatches(robot):
    path = Path([
        Waypoint.fromPose(Pose2d(2.0, 0.0, Rotation2d()))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    
    assert (
        not command.isFinished()
    ), "Should not finish while translation error remains above tolerance"

def testTranslationMinimumBaselineRaisesControllerOutputOutsideTolerance(robot):
    floatLogs: dict[str, float] = {}
    booleanLogs: dict[str, bool] = {}
    
    def floatLoggingConsumer(value: tuple[str, float]) -> None:
        nonlocal floatLogs
        floatLogs[value[0]] = value[1]
    def booleanLoggingConsumer(value: tuple[str, bool]) -> None:
        nonlocal booleanLogs
        booleanLogs[value[0]] = value[1]
    
    FollowPathV2.setFloatLoggingConsumer(floatLoggingConsumer)
    FollowPathV2.setBooleanLoggingConsumer(booleanLoggingConsumer)
    path = Path(
        [TranslationTarget(Translation2d(0.10, 0.0))],
        constraints=PathConstraints(
            maxVelocityMetersPerSec=2.0,
            minVelocityMetersPerSec=1.25,
            maxAccelerationMetersPerSec2=1000.0,
            endTranslationToleranceMeters=0.01
        )
    )
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    
    assert floatLogs["FollowPath/rawTranslationControllerOutput"] < 1.25
    assert floatLogs["FollowPath/translationControllerOutput"] == pytest.approx(1.25)
    assert booleanLogs["FollowPath/translationMinimumApplied"]

def testRollingEndpointKeepsAchievedVelocityWithoutWaitingForHeading(robot):
    robot.setRobotRelativeSpeeds(ChassisVelocities(1.1, 0, 0.2))
    path = Path(
        [Waypoint.fromPose(Pose2d(0.02, 0, Rotation2d.fromDegrees(90.0)))],
        constraints=PathConstraints(
            maxVelocityMetersPerSec=2.0,
            minVelocityMetersPerSec=1.25
        )
    )
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    assert command.isFinished()
    
    command.end(False)
    assert robot.getRobotRelativeSpeeds().vx == pytest.approx(1.1)
    assert robot.getRobotRelativeSpeeds().omega == pytest.approx(0.2)
    
    # Cancellation must never retain a successful-handoff output.
    command.end(True)
    speeds = robot.getRobotRelativeSpeeds()
    assert (speeds.vx, speeds.vy, speeds.omega) == pytest.approx((0.0, 0.0, 0.0))

def testRotationMinimumBaselineRaisesControllerOutputOutsideTolerance(robot):
    floatLogs: dict[str, float] = {}
    booleanLogs: dict[str, bool] = {}
    
    def floatLoggingConsumer(value: tuple[str, float]) -> None:
        nonlocal floatLogs
        floatLogs[value[0]] = value[1]
    def booleanLoggingConsumer(value: tuple[str, bool]) -> None:
        nonlocal booleanLogs
        booleanLogs[value[0]] = value[1]
    
    FollowPathV2.setFloatLoggingConsumer(floatLoggingConsumer)
    FollowPathV2.setBooleanLoggingConsumer(booleanLoggingConsumer)
    path = Path(
        [
            TranslationTarget(Translation2d(0.0, 0.0)),
            RotationTarget(Rotation2d.fromDegrees(5.0), 0.5, False),
            TranslationTarget(Translation2d(1.0, 0.0))
        ],
        constraints=PathConstraints(
            maxVelocityDegPerSec=180.0,
            minVelocityDegPerSec=60.0,
            maxAccelerationDegPerSec2=10000.0,
            endRotationToleranceDeg=0.5
        )
    )
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    
    assert floatLogs["FollowPath/rawRotationControllerOutput"] < math.radians(60.0)
    assert floatLogs["FollowPath/rotationControllerOutput"] == pytest.approx(math.radians(60.0))
    assert booleanLogs["FollowPath/rotationMinimumApplied"]

def testRotationMinimumBaselineTurnsOffInsideTolerance(robot):
    robot.setPose(Pose2d(0.0, 0.0, Rotation2d.fromDegrees(4.8)))
    
    floatLogs: dict[str, float] = {}
    booleanLogs: dict[str, bool] = {}
    
    def floatLoggingConsumer(value: tuple[str, float]) -> None:
        nonlocal floatLogs
        floatLogs[value[0]] = value[1]
    def booleanLoggingConsumer(value: tuple[str, bool]) -> None:
        nonlocal booleanLogs
        booleanLogs[value[0]] = value[1]
    
    FollowPathV2.setFloatLoggingConsumer(floatLoggingConsumer)
    FollowPathV2.setBooleanLoggingConsumer(booleanLoggingConsumer)
    
    path = Path(
        [
            TranslationTarget(Translation2d()),
            RotationTarget(Rotation2d.fromDegrees(5.0), 0.5, False),
            TranslationTarget(Translation2d(1.0, 0.0))
        ],
        constraints=PathConstraints(
            maxVelocityDegPerSec=180.0,
            minVelocityDegPerSec=60.0
        )
    )
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    
    assert (
        floatLogs["FollowPath/clampedRotationControllerOutput"]
        == pytest.approx(floatLogs["FollowPath/rotationControllerOutput"])
    )
    assert not booleanLogs["FollowPath/rotationMinimumApplied"]

def testCompletedRotationReleasesItsRangedLimitsWhileHoldingTheHeading(robot):
    logs: dict[str, float] = {}
    
    def loggingConsumer(value: tuple[str, float]) -> None:
        nonlocal logs
        logs[value[0]] = value[1]
    
    FollowPathV2.setFloatLoggingConsumer(loggingConsumer)
    path = Path(
        [
            TranslationTarget.fromXY(0.0, 0.0),
            RotationTarget(Rotation2d.fromDegrees(5.0), 0.5, False),
            TranslationTarget.fromXY(1, 0),
            TranslationTarget.fromXY(3, 0)
        ],
        constraints=PathConstraints(
            minVelocityDegPerSec=[RangedConstraint(60, 0, 0)],
            maxVelocityDegPerSec=[RangedConstraint(70, 0, 0)]
        )
    )
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    assert logs["FollowPath/minRotationVelocityDegPerSec"] == 60
    
    robot.setPose(Pose2d(1.0, 0.0, Rotation2d()))
    runExecute(command, robot)
    assert command.getCurrentRotationElementIndex() == -1
    assert logs["FollowPath/minRotationVelocityDegPerSec"] == 0
    assert (
        logs["FollowPath/maxRotationVelocityDegPerSec"]
        == TEST_GLOBAL_CONSTRAINTS.maxVelocityDegPerSec
    )
    assert (
        logs["FollowPath/rawRotationControllerOutput"]
        == logs["FollowPath/rotationControllerOutput"]
    )
    assert logs["FollowPath/targetRotationDeg"] == pytest.approx(5.0)

def testRotationIndexTransitionsToNoActiveTargetAfterLastRotation(robot):
    path = Path([
        TranslationTarget(Translation2d()),
        RotationTarget(Rotation2d.fromDegrees(90.0), 0.5),
        TranslationTarget(Translation2d(2.0, 0.0)),
        TranslationTarget(Translation2d(2.0, 0.0))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    
    assert (
        command.getCurrentRotationElementIndex() == 1
    ), "Expected active rotation target on current segment"
    
    robot.setPose(Pose2d(1.0, 0.0, Rotation2d.fromDegrees(90.0)))
    runExecute(command, robot)
    
    assert (
        command.getCurrentRotationElementIndex() == -1
    ), "Expected no active rotation target after last one is completed"
    assert (
        not command.isFinished()
    ), "Should not finish until final translation is reached"
    
    robot.setPose(Pose2d(2.0, 0.0, Rotation2d.fromDegrees(90.0)))
    runExecute(command, robot)
    
    assert (
        command.isFinished()
    ), "Final position and heading complete the path without waiting for velocity"
    assert robot.getRobotRelativeSpeeds().vx == 0
    assert robot.getRobotRelativeSpeeds().omega == 0

def testEventTriggersFireOnceInOrderAsProgressAdvances(robot):
    keyA = newEventKey("event-order-a")
    keyB = newEventKey("event-order-b")
    firedOrder: list[str] = []
    
    def eventConsumer(key: str) -> None:
        nonlocal firedOrder
        firedOrder.append(key)
        
    FollowPathV2.registerEventTrigger(keyA, lambda: eventConsumer("A"))
    FollowPathV2.registerEventTrigger(keyB, lambda: eventConsumer("B"))
    
    path = Path([
        TranslationTarget(Translation2d()),
        EventTrigger(0.2, keyA),
        EventTrigger(0.7, keyB),
        TranslationTarget(Translation2d(10.0, 0.0))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    
    runExecute(command, robot)
    assert (
        firedOrder == []
    ), "No event should fire at segment progress 0.0"
    
    robot.setPose(Pose2d(3.0, 0.0, Rotation2d()))
    runExecute(command, robot)
    assert (
        firedOrder == ["A"]
    ), "First event should fire once when tRatio is reached"
    
    robot.setPose(Pose2d(8.0, 0.0, Rotation2d()))
    runExecute(command, robot)
    assert (
        firedOrder == ["A", "B"]
    ), "Second event should fire after first, in path order"
    
    robot.setPose(Pose2d(9.5, 0.0, Rotation2d()))
    runExecute(command, robot)
    assert (
        firedOrder == ["A", "B"]
    ), "Events should not refired once already triggered"

def testEventTriggerOnDegenerateSegmentFiresImmediatelyAndOnlyOnce(robot):
    key = newEventKey("event-degenerate")
    fireCount = 0
    
    def eventConsumer() -> None:
        nonlocal fireCount
        fireCount += 1
    
    FollowPathV2.registerEventTrigger(key, eventConsumer)
    path = Path([
        TranslationTarget(Translation2d()),
        EventTrigger(0.5, key),
        TranslationTarget(Translation2d()),
        TranslationTarget(Translation2d(1.0, 0.0))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    
    runExecute(command, robot)
    assert (
        fireCount == 1
    ), "Degenerate event segment should trigger immediately when processed"
    
    runExecute(command, robot)
    assert (
        fireCount == 1
    ), "Degenerate event should still fire only once"

def testEventTriggerOnFutureSegmentDoesNotFireEarly(robot):
    key = newEventKey("event-future")
    fireCount = 0
    
    def eventConsumer() -> None:
        nonlocal fireCount
        fireCount += 1
    
    FollowPathV2.registerEventTrigger(key, eventConsumer)
    path = Path([
        TranslationTarget(Translation2d()),
        TranslationTarget(Translation2d(1.0, 0.0)),
        EventTrigger(0.1, key),
        TranslationTarget(Translation2d(2.0, 0.0))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    
    runExecute(command, robot)
    robot.setPose(Pose2d(0.6, 0.0, Rotation2d()))
    runExecute(command, robot)
    assert (
        fireCount == 0
    ), "Future-segment event must not fire while still on current segment"
    
    robot.setPose(Pose2d(1.2, 0.0, Rotation2d()))
    runExecute(command, robot)
    assert (
        fireCount == 1
    ), "Event should fire once robot progresses onto owning segment"

def testInvalidPathFinishesImmediatelyAndCommandsZeroSpeeds(robot):
    robot.setRobotRelativeSpeeds(ChassisVelocities(1.5, -0.3, 0.7))
    
    invalidPath = Path([
        RotationTarget(Rotation2d.fromDegrees(30.0), 0.5)
    ])
    
    command = createCommand(invalidPath, robot)
    command.initialize()
    runExecute(command, robot)
    
    assert (
        command.isFinished()
    ), "Invalid path should finish immediately"
    speeds = robot.getRobotRelativeSpeeds()
    assert (
        (speeds.vx, speeds.vy, speeds.omega) == pytest.approx((0.0, 0.0, 0.0))
    ), "Invalid path execution should command zero speeds"

def testEndStopsCommandedMotion(robot):
    path = Path([
        TranslationTarget(Translation2d(3.0, 0.0))
    ])
    
    command = createCommand(path, robot)
    command.initialize()
    runExecute(command, robot)
    
    speeds = robot.getRobotRelativeSpeeds()
    assert (
        (speeds.vx, speeds.vy, speeds.omega) != pytest.approx((0.0, 0.0, 0.0))
    ), "Command should produce motion before ending"
    command.end(False)
    newSpeeds = robot.getRobotRelativeSpeeds()
    assert (
        (newSpeeds.vx, newSpeeds.vy, newSpeeds.omega) == pytest.approx((0.0, 0.0, 0.0))
    ), "end() should command zero speeds"

# rotationOverrideRejectsNullInputs omitted as type checker already enforces non-None values

def testNormalRotationRunsWhenOverrideInactive(robot):
    
    floatLogs: dict[str, float] = {}
    booleanLogs: dict[str, bool] = {}
    
    def floatLoggingConsumer(value: tuple[str, float]) -> None:
        nonlocal floatLogs
        floatLogs[value[0]] = value[1]
    def booleanLoggingConsumer(value: tuple[str, bool]) -> None:
        nonlocal booleanLogs
        booleanLogs[value[0]] = value[1]
    
    FollowPathV2.setFloatLoggingConsumer(floatLoggingConsumer)
    FollowPathV2.setBooleanLoggingConsumer(booleanLoggingConsumer)
    
    command = createCommand(createDegenerateRotationPath(5.0), robot)
    command.initialize()
    runExecute(command, robot)
    
    expectedOmega = 5.0 * math.radians(5.0)
    assert robot.getRobotRelativeSpeeds().omega == pytest.approx(expectedOmega)
    assert floatLogs["FollowPath/rotationPidOutputRadPerSec"] == pytest.approx(expectedOmega)
    assert floatLogs["FollowPath/rotationControllerOutput"] == pytest.approx(expectedOmega)
    assert floatLogs["FollowPath/outputOmegaRadPerSec"] == pytest.approx(expectedOmega)
    assert floatLogs["FollowPath/rotationOverrideOmegaRadPerSec"] == pytest.approx(0.0)
    assert not booleanLogs["FollowPath/rotationOverrideActive"]
    assert not booleanLogs["FollowPath/rotationOverrideBypassesConstraints"]

def testRotationOverrideSupplierRunsEachExecute(robot):
    supplierCalls = 0
    
    def floatSupplier() -> float:
        nonlocal supplierCalls
        supplierCalls += 1
        return 0.25
    
    FollowPathV2.overrideRotation(floatSupplier)
    
    command = createCommand(createDegenerateRotationPath(1.0), robot)
    command.initialize()
    runExecute(command, robot)
    runExecute(command, robot)
    
    assert (
        supplierCalls == 2
    ), "Override supplier should be sampled every execute cycle"
    assert robot.getRobotRelativeSpeeds().omega == pytest.approx(0.25)
    
def testLimitedRotationOverrideRespectsPathConstraints(robot):
    
    floatLogs: dict[str, float] = {}
    booleanLogs: dict[str, bool] = {}
    
    def floatLoggingConsumer(value: tuple[str, float]) -> None:
        nonlocal floatLogs
        floatLogs[value[0]] = value[1]
    def booleanLoggingConsumer(value: tuple[str, bool]) -> None:
        nonlocal booleanLogs
        booleanLogs[value[0]] = value[1]
    
    FollowPathV2.setFloatLoggingConsumer(floatLoggingConsumer)
    FollowPathV2.setBooleanLoggingConsumer(booleanLoggingConsumer)
    FollowPathV2.overrideRotation(
        lambda: 10.0,
        FollowPathV2.RotationOverrideBehavior.RESPECT_CONSTRAINTS
    )
    
    command = createCommand(createDegenerateRotationPath(1.0), robot)
    command.initialize()
    runExecute(command, robot)
    
    expectedLimitedOmega = math.radians(
        TEST_GLOBAL_CONSTRAINTS.maxAccelerationDegPerSec2
    ) * 0.02
    assert robot.getRobotRelativeSpeeds().omega == pytest.approx(expectedLimitedOmega)
    assert floatLogs["FollowPath/rotationOverrideOmegaRadPerSec"] == pytest.approx(10.0)
    assert floatLogs["FollowPath/outputOmegaRadPerSec"] == pytest.approx(expectedLimitedOmega)
    assert booleanLogs["FollowPath/rotationOverrideActive"]
    assert not booleanLogs["FollowPath/rotationOverrideBypassesConstraints"]

def testDefaultRotationOverrideSkipsPathFollowerOmegaLimits(robot):
    
    floatLogs: dict[str, float] = {}
    booleanLogs: dict[str, bool] = {}
    
    def floatLoggingConsumer(value: tuple[str, float]) -> None:
        nonlocal floatLogs
        floatLogs[value[0]] = value[1]
    def booleanLoggingConsumer(value: tuple[str, bool]) -> None:
        nonlocal booleanLogs
        booleanLogs[value[0]] = value[1]
    
    FollowPathV2.setFloatLoggingConsumer(floatLoggingConsumer)
    FollowPathV2.setBooleanLoggingConsumer(booleanLoggingConsumer)
    FollowPathV2.overrideRotation(
        lambda: 10.0
    )
    
    command = createCommand(createDegenerateRotationPath(1.0), robot)
    command.initialize()
    runExecute(command, robot)
    
    speeds = robot.getRobotRelativeSpeeds()
    assert speeds.vx == pytest.approx(0.0)
    assert speeds.vy == pytest.approx(0.0)
    assert speeds.omega == pytest.approx(10.0)
    assert floatLogs["FollowPath/rotationOverrideOmegaRadPerSec"] == pytest.approx(10.0)
    assert floatLogs["FollowPath/rotationControllerOutput"] == pytest.approx(10.0)
    assert floatLogs["FollowPath/outputOmegaRadPerSec"] == pytest.approx(10.0)
    assert booleanLogs["FollowPath/rotationOverrideActive"]
    assert booleanLogs["FollowPath/rotationOverrideBypassesConstraints"]

def testClearRotationOverrideRestoresNormalRotationForNewCommands(robot):
    overrideRobot = robot
    FollowPathV2.overrideRotation(lambda: 10.0)
    overrideCommand = createCommand(createDegenerateRotationPath(5.0), overrideRobot)
    overrideCommand.initialize()
    runExecute(overrideCommand, overrideRobot)
    assert overrideRobot.getRobotRelativeSpeeds().omega == pytest.approx(10.0)
    
    FollowPathV2.clearRotationOverride()
    
    normalRobot = MutableRobot(Pose2d())
    FollowPathV2.setTimestampSupplier(normalRobot.getTimestampSeconds)
    normalCommand = createCommand(createDegenerateRotationPath(5.0), normalRobot)
    normalCommand.initialize()
    runExecute(normalCommand, normalRobot)
    
    expectedOmega = 5.0 * math.radians(5.0)
    assert normalRobot.getRobotRelativeSpeeds().omega == pytest.approx(expectedOmega)

def testShouldMirrorVerticallyWhenSupplierReturnsTrue(robot):
    originalSymmetryType = FlippingUtil.symmetryType
    try:
        FlippingUtil.symmetryType = FlippingUtil.FieldSymmetry.kRotational
        
        loggedPathTranslations: list[Translation2d] = []
        
        def loggingConsumer(value: tuple[str, list[Translation2d]]) -> None:
            nonlocal loggedPathTranslations
            if value[0] == "FollowPath/pathTranslations":
                loggedPathTranslations = value[1]
        
        FollowPathV2.setTranslationListLoggingConsumer(loggingConsumer)
        
        path = Path([
            TranslationTarget(Translation2d(1.0, 2.0)),
            TranslationTarget(Translation2d(3.0, 4.0))
        ])
        
        command = createCommand(path, robot).withShouldMirror(lambda: True)
        command.initialize()
        
        assert (
            loggedPathTranslations != []
        ), "Expected path translation list to be logged during initialization"
        assert loggedPathTranslations[0].x == pytest.approx(1.0)
        assert (
            loggedPathTranslations[0].y
            == pytest.approx(FlippingUtil.fieldSizeY - 2.0)
        )
        assert loggedPathTranslations[1].x == pytest.approx(3.0)
        assert (
            loggedPathTranslations[1].y
            == pytest.approx(FlippingUtil.fieldSizeY - 4.0)
        )

    finally:
        FlippingUtil.symmetryType = originalSymmetryType

def testShouldMirrorDoesNothingWhenSupplierReturnsFalse(robot):
    originalSymmetryType = FlippingUtil.symmetryType
    try:
        FlippingUtil.symmetryType = FlippingUtil.FieldSymmetry.kRotational
        
        loggedPathTranslations: list[Translation2d] = []
        
        def loggingConsumer(value: tuple[str, list[Translation2d]]) -> None:
            nonlocal loggedPathTranslations
            if value[0] == "FollowPath/pathTranslations":
                loggedPathTranslations = value[1]
        
        FollowPathV2.setTranslationListLoggingConsumer(loggingConsumer)
        
        path = Path([
            TranslationTarget(Translation2d(1.0, 2.0)),
            TranslationTarget(Translation2d(3.0, 4.0))
        ])
        
        command = createCommand(path, robot).withShouldMirror(lambda: False)
        command.initialize()
        
        assert (
            loggedPathTranslations != []
        ), "Expected path translation list to be logged during initialization"
        assert loggedPathTranslations[0].x == pytest.approx(1.0)
        assert loggedPathTranslations[0].y == pytest.approx(2.0)
        assert loggedPathTranslations[1].x == pytest.approx(3.0)
        assert loggedPathTranslations[1].y == pytest.approx(4.0)

    finally:
        FlippingUtil.symmetryType = originalSymmetryType

def testShouldFlipUsesRotationalSymmetryEvenIfGlobalSymmetryIsMirrored(robot):
    originalSymmetryType = FlippingUtil.symmetryType
    try:
        FlippingUtil.symmetryType = FlippingUtil.FieldSymmetry.kMirrored
        
        loggedPathTranslations: list[Translation2d] = []
        
        def loggingConsumer(value: tuple[str, list[Translation2d]]) -> None:
            nonlocal loggedPathTranslations
            if value[0] == "FollowPath/pathTranslations":
                loggedPathTranslations = value[1]
        
        FollowPathV2.setTranslationListLoggingConsumer(loggingConsumer)
        
        path = Path([
            TranslationTarget(Translation2d(1.0, 2.0)),
            TranslationTarget(Translation2d(3.0, 4.0))
        ])
        
        command = createCommand(path, robot).withShouldFlip(lambda: True)
        command.initialize()
        
        assert (
            loggedPathTranslations != []
        ), "Expected path translation list to be logged during initialization"
        assert (
            loggedPathTranslations[0].x
            == pytest.approx(FlippingUtil.fieldSizeX - 1.0)
        )
        assert (
            loggedPathTranslations[0].y
            == pytest.approx(FlippingUtil.fieldSizeY - 2.0)
        )
        assert (
            loggedPathTranslations[1].x
            == pytest.approx(FlippingUtil.fieldSizeX - 3.0)
        )
        assert (
            loggedPathTranslations[1].y
            == pytest.approx(FlippingUtil.fieldSizeY - 4.0)
        )
        assert (
            FlippingUtil.FieldSymmetry.kMirrored == FlippingUtil.symmetryType
        ), "flip() should restore prior symmetry type"

    finally:
        FlippingUtil.symmetryType = originalSymmetryType

@pytest.mark.parametrize("degrees, offset", [
    (0, -0.0016),
    (0, 0),
    (0, 0.0016),
    (37, -0.0016),
    (37, 0.0016),
    (90, 0.0016),
    (180, -0.0016)
])
def testCrossTrackAfterEarlyHandoffMeasuresOnlySidewaysDistance(
    robot,
    degrees,
    offset
):
    angle = Rotation2d.fromDegrees(degrees)
    tangent = Translation2d(angle.cos(), angle.sin())
    normal = Translation2d(-angle.sin(), angle.cos())
    robot.setPose(Pose2d(tangent * -1.2, Rotation2d()))
    
    logs: dict[str, float] = {}
    poses: dict[str, Pose2d] = {}
    
    def floatLoggingConsumer(value: tuple[str, float]) -> None:
        nonlocal logs
        logs[value[0]] = value[1]
    def poseLoggingConsumer(value: tuple[str, Pose2d]) -> None:
        nonlocal poses
        poses[value[0]] = value[1]
    
    FollowPathV2.setFloatLoggingConsumer(floatLoggingConsumer)
    FollowPathV2.setPoseLoggingConsumer(poseLoggingConsumer)
    
    path = Path([
        TranslationTarget(tangent * -1.2),
        TranslationTarget.fromXY(0.0, 0.0, 0.8),
        TranslationTarget(tangent * 2)
    ])
    
    command = createCrossTrackCommand(path, robot, PIDController(0.5, 0.0, 0.0))
    command.initialize()
    robot.setPose(Pose2d(tangent * -0.79 + normal * offset, Rotation2d()))
    runExecute(command, robot)
    
    assert (
        command.getCurrentTranslationElementIndex() == 2
    ), "Exercise the segment after an early handoff"
    assert logs["FollowPath/crossTrackError"] == pytest.approx(offset)
    assert poses["FollowPath/closestPoint"].x == pytest.approx(tangent.x * -0.79)
    assert poses["FollowPath/closestPoint"].y == pytest.approx(tangent.y * -0.79)
    assert robot.getRobotRelativeSpeeds().vx == pytest.approx(0.5 * -offset * normal.x)
    assert robot.getRobotRelativeSpeeds().vy == pytest.approx(0.5 * -offset * normal.y)
    assert (
        logs["FollowPath/currentSegmentProgress"] == pytest.approx(0.0)
    ), "Handoff progress must remain clamped even when CTE projects before the segment"
    command.end(True)

@pytest.mark.parametrize("along", [0.5, 2.5])
def testCrossTrackCorrectionStaysNormalToTheSegmentIncludingPastItsEndpoint(
    robot,
    along
):
    angle = Rotation2d.fromDegrees(37)
    tangent = Translation2d(angle.cos(), angle.sin())
    normal = Translation2d(-angle.sin(), angle.cos())
    
    path = Path([
        TranslationTarget.fromXY(0.0, 0.0),
        TranslationTarget(tangent * 2)
    ])
    
    command = createCrossTrackCommand(path, robot, PIDController(0.5, 0.0, 0.0))
    command.initialize()
    robot.setPose(Pose2d(tangent * along + normal * 0.2, Rotation2d()))
    for _ in range(5):
        runExecute(command, robot)
    
    speeds = robot.getRobotRelativeSpeeds()
    assert speeds.vx == pytest.approx(normal.x * -0.1)
    assert speeds.vy == pytest.approx(normal.y * -0.1)
    command.end(True)

def testCoincidentSegmentCannotTurnStoredCrossTrackIntegralIntoMotion(robot):
    
    logs: dict[str, float] = {}
    def loggingConsumer(value: tuple[str, float]) -> None:
        nonlocal logs
        logs[value[0]] = value[1]
    
    FollowPathV2.setFloatLoggingConsumer(loggingConsumer)
    path = Path([
        TranslationTarget.fromXY(0.0, 0.0),
        TranslationTarget.fromXY(1.0, 0.0, 0.3),
        TranslationTarget.fromXY(1.0, 0.0)
    ])
    
    command = createCrossTrackCommand(path, robot, PIDController(0.5, 1, 0.1))
    command.initialize()
    robot.setPose(Pose2d(0.2, 0.2, Rotation2d()))
    for _ in range(5):
        runExecute(command, robot)
    
    robot.setPose(Pose2d(1.0, 0.2, Rotation2d()))
    for _ in range(10):
        runExecute(command, robot)
    
    assert command.getCurrentTranslationElementIndex() == 2
    assert logs["FollowPath/crossTrackError"] == pytest.approx(0.0)
    speeds = robot.getRobotRelativeSpeeds()
    assert speeds.vx == pytest.approx(0.0)
    assert speeds.vy == pytest.approx(0.0)
    command.end(True)
