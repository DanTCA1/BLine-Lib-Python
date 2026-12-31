from typing import cast

import pytest
from wpimath.geometry import Pose2d, Rotation2d, Translation2d

from bline.path import (
    DefaultGlobalConstraints,
    EventTrigger,
    Path,
    PathConstraints,
    PreparedPath,
    RotationTarget,
    TranslationTarget,
    Waypoint,
)

GLOBALS = DefaultGlobalConstraints(5.0, 6.0, 700.0, 1400.0, 0.05, 2.0, 0.2)

def path(*elements):
    return Path(list(elements), None, GLOBALS)

def testValidityAndExecutionAgreeAfterEditingConstraintsOrElements():
    p = path(TranslationTarget.fromXY(1.0, 2.0))
    p.setPathConstraints(PathConstraints(maxAccelerationMetersPerSec2=0.0))
    
    assert not p.isValid()
    with pytest.raises(ValueError):
        PreparedPath.create(p, None, None)
    
    assert (
        p.getTranslations() == [Translation2d(1.0, 2.0)]
    ), "Geometry does not require valid motion constraints"
    p.setPathConstraints(PathConstraints(maxAccelerationMetersPerSec2=2.0))
    assert p.isValid()
    
    PreparedPath.create(p, None, None)
    
    p.setElement(0, RotationTarget(Rotation2d(), 0.5))
    assert not p.isValid()

def testReorderingRejectsLostOrDuplicatedElementsWithoutChangingThePath():
    p = path(
        TranslationTarget.fromXY(1.0, 0.0),
        TranslationTarget.fromXY(2.0, 0.0),
        TranslationTarget.fromXY(3.0, 0.0)
    )
    original = p.getPathElements()
    for order in [
        None,
        [0, 1],
        [0, 0, 2],
        [-1, 1, 2],
        [0, 1, 3],
        [0, None, 2]
    ]:
        with pytest.raises(ValueError):
            p.reorderElements(order)
        assert p.getPathElements() == original
    
    p.reorderElements([2, 0, 1])
    assert (
        p.getPathElements()
        == [original[2], original[0], original[1]]
    )

def testAuthoredStartNeverUsesTheDestinationAndMatchesExecutionResetHeading():
    for p in [
        path(Waypoint.fromXY(4.0, 3.0, Rotation2d.fromDegrees(90))),
        path(RotationTarget(Rotation2d(), 0.5), TranslationTarget.fromXY(4.0, 3.0)),
        path(EventTrigger(0.2, "intake"), TranslationTarget.fromXY(4.0, 3.0))
    ]:
        assert p.getAuthoredStartPose() is None
        with pytest.raises(RuntimeError):
            p.getStartPose()
    
    p = path(
        TranslationTarget.fromXY(1.0, 2.0),
        Waypoint.fromXY(4.0, 3.0, Rotation2d.fromDegrees(90))
    )
    fallback = Rotation2d.fromDegrees(30.0)
    
    assert p.getStartPose(fallback) == Pose2d(1.0, 2.0, fallback)
    assert (
        p.getAuthoredStartPose(fallback)
        == cast(
            PreparedPath.AuthoredStart,
            PreparedPath.create(p, None, None).authoredStart
        ).pose(fallback)
    )
    p.setElement(0, Waypoint.fromXY(1.0, 2.0, Rotation2d.fromDegrees(15.0)))
    p.setFlipped(True).setMirrored(True)
    first = cast(Waypoint, p.getPathElements()[0])
    assert (
        p.getStartPose(fallback)
        == Pose2d(
            first.translationTarget.translation,
            first.rotationTarget.rotation
        )
    )

def testGetTranslationsReturnsTranslationVerticesExpandingWaypoints():
    p = path(
        Waypoint.fromPose(Pose2d(0.0, 0.0, Rotation2d.fromDegrees(45.0))),
        RotationTarget(Rotation2d.fromDegrees(90.0), 0.5),
        TranslationTarget(Translation2d(1.0, 0.0)),
        Waypoint.fromPose(Pose2d(2.0, 0.0, Rotation2d.fromDegrees(180.0)))
    )
    
    assert (
        p.getTranslations()
        == [
            Translation2d(0.0, 0.0),
            Translation2d(1.0, 0.0),
            Translation2d(2.0, 0.0)
        ]
    )

def testGetTranslationsHandlesSinglePointAndInvalidPath():
    singlePoint = path(TranslationTarget.fromXY(2.0, 3.0))
    
    assert singlePoint.getTranslations() == [Translation2d(2.0, 3.0)]
    
    invalid = path(RotationTarget(Rotation2d.fromDegrees(90.0), 0.5))
    assert not invalid.isValid()
    assert invalid.getTranslations() == []
