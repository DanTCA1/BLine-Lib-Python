import logging
from typing import cast

import pytest
from wpimath.geometry import Pose2d, Rotation2d, Translation2d

from bline.path import (
    DefaultGlobalConstraints,
    EventTrigger,
    Path,
    PathConstraints,
    RangedConstraint,
    RotationTarget,
    RotationTargetConstraint,
    TranslationTarget,
    TranslationTargetConstraint,
    Waypoint,
    WaypointConstraint,
)

GLOBALS = DefaultGlobalConstraints(5.0, 6.0, 700.0, 1400.0, 0.05, 2.0, 0.2)

def testReusablePresetsResolveRangesAndOverlapsWithoutSharingMutableState():
    intake = PathConstraints(
        maxVelocityMetersPerSec=1.5,
        maxAccelerationMetersPerSec2=2.0,
        minVelocityMetersPerSec=0.4,
        maxVelocityDegPerSec=90.0,
        maxAccelerationDegPerSec2=180.0,
        minVelocityDegPerSec=15.0,
        endTranslationToleranceMeters=0.1
    )
    transit = PathConstraints(
        maxVelocityMetersPerSec=4.0,
        endTranslationToleranceMeters=0.2,
        endRotationToleranceDeg=5.0
    )
    limits = PathConstraints.combine([
        intake.inRange(1, 2),
        transit
    ])
    p = Path(
        [
            Waypoint.fromPose(Pose2d()),
            EventTrigger(0.2, "intake"),
            TranslationTarget.fromXY(1.0, 0.0),
            RotationTarget(Rotation2d(), 0.5),
            TranslationTarget.fromXY(2.0, 0.0),
            TranslationTarget.fromXY(3.0, 0.0)
        ],
        limits,
        GLOBALS
    )
    intake.setMaxVelocityMetersPerSec(9.0)
    transit.setMaxVelocityMetersPerSec(8.0)
    transit.setMaxVelocityMetersPerSec(7.0)
    
    resolved = p.getPathElementsWithConstraints()
    first = cast(WaypointConstraint, resolved[0][1])
    slow = cast(TranslationTargetConstraint, resolved[2][1])
    turn = cast(RotationTargetConstraint, resolved[3][1])
    fast = cast(TranslationTargetConstraint, resolved[5][1])
    
    assert first.maxVelocityMetersPerSec == 4
    assert slow.maxVelocityMetersPerSec == 1.5
    assert slow.maxAccelerationMetersPerSec2 == 2.0
    assert slow.minVelocityMetersPerSec == 0.4
    assert turn.maxVelocityDegPerSec == 90.0
    assert turn.maxAccelerationDegPerSec2 == 180.0
    assert turn.minVelocityDegPerSec == 15.0
    assert fast.maxVelocityMetersPerSec == 4
    assert fast.maxAccelerationMetersPerSec2 == GLOBALS.maxAccelerationMetersPerSec2
    assert p.getEndTranslationToleranceMeters() == 0.1
    assert p.getEndRotationToleranceDeg() == 5.0
    assert intake.maxVelocityMetersPerSec is not None
    assert intake.maxVelocityMetersPerSec[0].value == 9.0

def testRangeIntersectionKeepsAbsoluteOrdinalsAndWholePathTolerances():
    source = PathConstraints(
        maxVelocityMetersPerSec=[
            RangedConstraint(1.0, 1, 4),
            RangedConstraint(2.0, 8, 10)
        ],
        endTranslationToleranceMeters=0.2
    )
    
    restricted = source.inRange(3, 6)
    
    assert restricted.maxVelocityMetersPerSec == (RangedConstraint(1.0, 3, 4),)
    assert source.inRange(5, 6).maxVelocityMetersPerSec == ()
    assert restricted.minVelocityMetersPerSec is None
    assert restricted.endTranslationToleranceMeters == 0.2
    assert source.maxVelocityMetersPerSec is not None
    assert len(source.maxVelocityMetersPerSec) == 2.0
    with pytest.raises(ValueError):
        source.inRange(-1, 2)
    with pytest.raises(ValueError):
        source.inRange(3, 2)
    assert PathConstraints.combine([]).maxVelocityMetersPerSec is None

def testCopyPreservesAllMinimumConstraintRanges():
    constraints = PathConstraints(
        minVelocityMetersPerSec=[RangedConstraint(0.7, 1, 2)],
        minVelocityDegPerSec=[RangedConstraint(45.0, 3, 4)],
    )
    
    copy = constraints.copy()
    
    assert copy.minVelocityMetersPerSec is not None
    assert copy.minVelocityDegPerSec is not None
    
    assert copy.minVelocityMetersPerSec[0].value == pytest.approx(0.7)
    assert copy.minVelocityMetersPerSec[0].startOrdinal == 1
    assert copy.minVelocityMetersPerSec[0].endOrdinal == 2
    assert copy.minVelocityDegPerSec[0].value == pytest.approx(45.0)
    
def testRangedMinimumConstraintsResolveOnlyInsideTheirOrdinalRanges():
    constraints = PathConstraints(
        maxVelocityMetersPerSec=[RangedConstraint(3.0, 1, 1)],
        minVelocityMetersPerSec=[RangedConstraint(0.9, 1, 1)],
        maxVelocityDegPerSec=[RangedConstraint(300.0, 0, 0)],
        minVelocityDegPerSec=[RangedConstraint(80.0, 0, 0)]
    )
    path = Path(
        [
            TranslationTarget(Translation2d()),
            RotationTarget(Rotation2d.fromDegrees(90.0), 0.5),
            TranslationTarget(Translation2d(1.0, 0.0)),
            TranslationTarget(Translation2d(2.0, 0.0))
        ],
        constraints,
        GLOBALS
    )
    
    resolved = path.getPathElementsWithConstraints()
    firstTranslation = cast(TranslationTargetConstraint, resolved[0][1])
    rotation = cast(RotationTargetConstraint, resolved[1][1])
    secondTranslation = cast(TranslationTargetConstraint, resolved[2][1])
    thirdTranslation = cast(TranslationTargetConstraint, resolved[3][1])

    assert (
        firstTranslation.maxVelocityMetersPerSec
        == pytest.approx(GLOBALS.maxVelocityMetersPerSec)
    )
    assert firstTranslation.minVelocityMetersPerSec == pytest.approx(0.0)
    assert rotation.maxVelocityDegPerSec == pytest.approx(300.0)
    assert rotation.minVelocityDegPerSec == pytest.approx(80.0)
    assert secondTranslation.maxVelocityMetersPerSec == pytest.approx(3.0)
    assert secondTranslation.minVelocityMetersPerSec == pytest.approx(0.9)
    assert (
        thirdTranslation.maxVelocityMetersPerSec
        == pytest.approx(GLOBALS.maxVelocityMetersPerSec)
    )
    assert thirdTranslation.minVelocityMetersPerSec == pytest.approx(0.0)

def testMinimumGreaterThanMaximumWarnsAndFallsBackToGlobalDefault():
    sawWarning = False
    logger = logging.getLogger(Path.__module__)
    
    class WarningHandler(logging.Handler):
        def emit(self, record):
            nonlocal sawWarning
            if (
                record.levelno >= logging.WARNING and
                "Path constraint conflict" in record.getMessage()
            ):
                sawWarning = True
        
    handler = WarningHandler()
    logger.addHandler(handler)
    
    try:
        constraints = PathConstraints(
            maxVelocityMetersPerSec=1.0,
            minVelocityMetersPerSec=2.0
        )
        
        path = Path(
            [TranslationTarget(Translation2d(1.0, 0.0))],
            constraints,
            GLOBALS
        )
        
        assert path.isValid()
        assert not sawWarning, "Explicit validity checks must be silent"
        
        resolved = cast(
            TranslationTargetConstraint,
            path.getPathElementsWithConstraints()[0][1]
        )
        
        assert (
            resolved.maxVelocityMetersPerSec
            == pytest.approx(GLOBALS.maxVelocityMetersPerSec)
        )
        assert resolved.minVelocityMetersPerSec == pytest.approx(0.0)
        assert sawWarning, "Expected a warning for min/max conflict"

    finally:
        logger.removeHandler(handler)
