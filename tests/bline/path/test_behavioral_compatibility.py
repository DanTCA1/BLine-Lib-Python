import math
from pathlib import Path as FilePath
from typing import cast

import pytest
from commands2 import Command, CommandScheduler, Subsystem
from hal import AllianceStationID
from wpilib.simulation import DriverStationSim
from wpimath.controller import PIDController
from wpimath.geometry import Pose2d, Rotation2d, Translation2d
from wpimath.kinematics import ChassisSpeeds as ChassisVelocities

from bline.commands import FollowPathV2
from bline.field import FlippingUtil
from bline.following import DriveType, FollowerSession
from bline.path import (
    EventTrigger,
    Path,
    RangedConstraint,
    RotationTarget,
    TranslationTarget,
    TranslationTargetConstraint,
    Waypoint,
)

EXPECTED_TRANSLATIONS = [
    Translation2d(1.25, 2.50),
    Translation2d(4.75, 3.25),
    Translation2d(7.00, 1.50)
]

scheduler = CommandScheduler.getInstance()
timeSeconds = 0.0
originalFieldSizeX: float
originalFieldSizeY: float
originalSymmetryType: FlippingUtil.FieldSymmetry

def resetDriverStation():
    DriverStationSim.resetData()
    DriverStationSim.notifyNewData()

def resetScheduler():
    scheduler.cancelAll()
    scheduler.clearComposedCommands()

class DriveSubsystemTest(Subsystem):
    pass

class MutableRobot:
    pose = Pose2d()
    commandedSpeeds = ChassisVelocities()
    
    def getPose(self) -> Pose2d:
        return self.pose
    
    def setPose(self, pose: Pose2d):
        self.pose = pose
    
    def getSpeeds(self) -> ChassisVelocities:
        return self.commandedSpeeds
    
    def setSpeeds(self, speeds: ChassisVelocities):
        self.commandedSpeeds = speeds

def builder(robot: MutableRobot) -> FollowPathV2.Builder:
    return FollowPathV2.Builder(
        DriveType.SWERVE,
        DriveSubsystemTest(),
        robot.getPose,
        robot.setPose,
        robot.getSpeeds,
        robot.setSpeeds,
        PIDController(2.0, 0.0, 0.0),
        PIDController(2.0, 0.0, 0.0),
        PIDController(1.0, 0.0, 0.0)
    )

def tickScheduler():
    global timeSeconds
    timeSeconds += 0.02
    scheduler.run()

def scheduleAndRunOnce(command: Command):
    scheduler.schedule(command)
    tickScheduler()
    assert scheduler.isScheduled(command)

def resourceAutosDirectory() -> FilePath:
    resource = FilePath(__file__).parent.parent / "resources" / "behavior-parity" / "autos"
    assert (
        resource.is_dir()
    ), "Representative autos test resource must be present"
    return resource

def loadRepresentativePath():
    return Path.fromJsonFile(resourceAutosDirectory(), "behavior-parity")

def assertRepresentativeElements(elements):
    assert len(elements) == 5
    
    start = elements[0]
    assert isinstance(start, Waypoint)
    assert start.translationTarget.intermediateHandoffRadiusMeters == pytest.approx(0.30)
    assert start.rotationTarget.rotation.degrees() == pytest.approx(30.0)
    assert start.rotationTarget.tRatio == pytest.approx(0.0)
    assert not start.rotationTarget.profiledRotation
    
    event = elements[1]
    assert isinstance(event, EventTrigger)
    assert event.tRatio == pytest.approx(0.45)
    assert event.libKey == "behavior-parity-marker"
    
    rotation = elements[2]
    assert isinstance(rotation, RotationTarget)
    assert rotation.rotation.degrees() == pytest.approx(90.0)
    assert rotation.tRatio == pytest.approx(0.55)
    assert rotation.profiledRotation
    
    translation = elements[3]
    assert isinstance(translation, TranslationTarget)
    assert translation.intermediateHandoffRadiusMeters == pytest.approx(0.22)
    
    end = elements[4]
    assert isinstance(end, Waypoint)
    assert end.translationTarget.intermediateHandoffRadiusMeters == None
    assert end.rotationTarget.rotation.degrees() == pytest.approx(-45.0)
    assert end.rotationTarget.tRatio == pytest.approx(1.0)
    assert not end.rotationTarget.profiledRotation

def assertRepresentativeRotations(
    path: Path,
    startDegrees: float,
    intermediateDegrees: float,
    endDegrees: float
):
    elements = path.getPathElements()
    assert (
        cast(Waypoint, elements[0]).rotationTarget.rotation.degrees()
        == pytest.approx(startDegrees)
    )
    assert (
        cast(RotationTarget, elements[2]).rotation.degrees()
        == pytest.approx(intermediateDegrees)
    )
    assert (
        cast(Waypoint, elements[4]).rotationTarget.rotation.degrees()
        == pytest.approx(endDegrees)
    )

def assertRangedConstraint(
    constraints: tuple[RangedConstraint, ...] | None,
    index: int,
    value: float,
    startOrdinal: int,
    endOrdinal: int
):
    assert constraints is not None
    assert len(constraints) > index
    constraint = constraints[index]
    assert constraint.value == pytest.approx(value)
    assert constraint.startOrdinal == startOrdinal
    assert constraint.endOrdinal == endOrdinal

def assertPose(actual: Pose2d, expected: Pose2d):
    assert actual.translation().x == pytest.approx(expected.translation().x)
    assert actual.translation().y == pytest.approx(expected.translation().y)
    assert actual.rotation().degrees() == pytest.approx(expected.rotation().degrees())

@pytest.fixture(autouse=True)
def setup_and_teardown():
    global originalFieldSizeX, originalFieldSizeY, originalSymmetryType
    originalFieldSizeX = FlippingUtil.fieldSizeX
    originalFieldSizeY = FlippingUtil.fieldSizeY
    originalSymmetryType = FlippingUtil.symmetryType
    resetDriverStation()
    FollowerSession.setTimestampSupplier(lambda: timeSeconds)

    yield

    FollowerSession.setTimestampSupplier(None)
    resetScheduler()
    scheduler.enable()
    resetDriverStation()
    FlippingUtil.fieldSizeX = originalFieldSizeX
    FlippingUtil.fieldSizeY = originalFieldSizeY
    FlippingUtil.symmetryType = originalSymmetryType



def testRepresentativePathLoadsGeometryConstraintsAndDefaultsFromRealFiles():
    path = loadRepresentativePath()
    
    assert path.isValid()
    assert path.getTranslations() == EXPECTED_TRANSLATIONS
    assertRepresentativeElements(path.getPathElements())
    assert path.getEndTranslationToleranceMeters() == pytest.approx(0.04)
    assert path.getEndRotationToleranceDeg() == pytest.approx(1.75)
    
    defaults = path.getDefaultGlobalConstraints()
    assert defaults.maxVelocityMetersPerSec == pytest.approx(4.80)
    assert defaults.maxAccelerationMetersPerSec2 == pytest.approx(6.40)
    assert defaults.maxVelocityDegPerSec == pytest.approx(690.0)
    assert defaults.maxAccelerationDegPerSec2 == pytest.approx(1320.0)
    assert defaults.endTranslationToleranceMeters == pytest.approx(0.06)
    assert defaults.endRotationToleranceDeg == pytest.approx(2.25)
    assert defaults.intermediateHandoffRadiusMeters == pytest.approx(0.28)
    
    constraints = path.getPathConstraints()
    assertRangedConstraint(constraints.maxVelocityMetersPerSec, 0, 2.40, 0, 0)
    assertRangedConstraint(constraints.maxVelocityMetersPerSec, 1, 3.10, 1, 2)
    assertRangedConstraint(constraints.maxAccelerationMetersPerSec2, 0, 3.60, 0, 2)
    assertRangedConstraint(constraints.maxVelocityDegPerSec, 0, 420.0, 0, 2)
    assertRangedConstraint(constraints.maxAccelerationDegPerSec2, 0, 880.0, 0, 2)
    assertRangedConstraint(constraints.minVelocityMetersPerSec, 0, 0.55, 0, 0)
    assertRangedConstraint(constraints.minVelocityDegPerSec, 0, 35.0, 0, 2)
    
    resolved = path.getPathElementsWithConstraintsNoWaypoints()
    translationConstraints = [e[1] for e in resolved if isinstance(e[0], TranslationTarget)]
    translationConstraints = cast(list[TranslationTargetConstraint], translationConstraints)
    firstTranslation = translationConstraints[0]
    secondTranslation = translationConstraints[1]
    assert firstTranslation.maxVelocityMetersPerSec == pytest.approx(2.40)
    assert firstTranslation.maxAccelerationMetersPerSec2 == pytest.approx(3.60)
    assert firstTranslation.minVelocityMetersPerSec == pytest.approx(0.55)
    assert secondTranslation.maxVelocityMetersPerSec == pytest.approx(3.10)

def testExistingFieldDefaultsRemainStable():
    assert FlippingUtil.fieldSizeX == pytest.approx(16.54)
    assert FlippingUtil.fieldSizeY == pytest.approx(8.07)
    assert FlippingUtil.symmetryType == FlippingUtil.FieldSymmetry.kRotational

def testPublicPathAndBuilderUseConfiguredFieldDimensionsForFlipAndMirror():
    FlippingUtil.fieldSizeX = 18.0
    FlippingUtil.fieldSizeY = 9.0
    
    flippedPath = loadRepresentativePath()
    flippedPath.setFlipped(True)
    assert (
        [
            Translation2d(16.75, 6.50),
            Translation2d(13.25, 5.75),
            Translation2d(11.00, 7.50)
        ]
        == flippedPath.getTranslations()
    )
    assertRepresentativeRotations(flippedPath, -150.0, -90.0, 135.0)
    
    mirroredPath = loadRepresentativePath()
    mirroredPath.setMirrored(True)
    assert (
        [
            Translation2d(1.25, 6.50),
            Translation2d(4.75, 5.75),
            Translation2d(7.00, 7.50)
        ]
        == mirroredPath.getTranslations()
    )
    assertRepresentativeRotations(mirroredPath, -30.0, -90.0, 45.0)

    flippedRobot = MutableRobot()
    flippedCommand = (
        builder(flippedRobot)
        .withShouldFlip(lambda: True)
        .build(loadRepresentativePath())
        .withPoseReset()
        .ignoringDisable(True)
    )
    
    scheduleAndRunOnce(flippedCommand)
    assertPose(
        flippedRobot.getPose(),
        Pose2d(16.75, 6.50, Rotation2d.fromDegrees(-150.0))
    )
    
    resetScheduler()
    
    mirroredRobot = MutableRobot()
    mirroredCommand = (
        builder(mirroredRobot)
        .build(loadRepresentativePath())
        .withPoseReset()
        .withShouldMirror(lambda: True)
        .ignoringDisable(True)
    )
    
    scheduleAndRunOnce(mirroredCommand)
    assertPose(
        mirroredRobot.getPose(),
        Pose2d(1.25, 6.50, Rotation2d.fromDegrees(-30.0))
    )

def testDefaultAllianceSupplierFlipsFollowerForRedAlliance():
    DriverStationSim.setAllianceStationId(AllianceStationID.kRed1)
    DriverStationSim.notifyNewData()
    robot = MutableRobot()
    command = (
        builder(robot)
        .withDefaultShouldFlip()
        .build(loadRepresentativePath())
        .withPoseReset()
        .ignoringDisable(True)
    )
    
    scheduleAndRunOnce(command)
    
    assertPose(
        robot.getPose(),
        Pose2d(15.29, 5.57, Rotation2d.fromDegrees(-150.0))
    )

def testFollowerObservesMutableRobotPoseThroughRealCommandScheduler():
    robot = MutableRobot()
    follower = (
        builder(robot)
        .build(loadRepresentativePath())
        .withPoseReset()
        .ignoringDisable(True)
    )
    markerRan = False
    
    def setMarkerRan():
        nonlocal markerRan
        markerRan = True
    
    FollowPathV2.registerEventTrigger(
        "behavior-parity-marker",
        setMarkerRan
    )
    
    scheduler.schedule(follower)
    tickScheduler()
    
    assert scheduler.isScheduled(follower)
    assertPose(
        robot.pose,
        Pose2d(1.25, 2.50, Rotation2d.fromDegrees(30.0))
    )
    assert (
        math.hypot(robot.commandedSpeeds.vx, robot.commandedSpeeds.vy) > 0
    ), "Follower should command translation while the mutable pose is at the path start"
    
    robot.setPose(Pose2d(4.75, 3.25, Rotation2d.fromDegrees(90.0)))
    for _ in range(3):
        tickScheduler()
    assert markerRan, "Loaded event marker should schedule a real Commands v2 command"
    
    robot.setPose(Pose2d(7.00, 1.50, Rotation2d.fromDegrees(-45.0)))
    for _ in range(100):
        if not scheduler.isScheduled(follower):
            break
        
        tickScheduler()
    
    assert (
        not scheduler.isScheduled(follower)
    ), "Follower should finish at the loaded path endpoint"
    speeds = robot.commandedSpeeds
    assert speeds.vx == pytest.approx(0.0)
    assert speeds.vy == pytest.approx(0.0)
    assert speeds.omega == pytest.approx(0.0)
