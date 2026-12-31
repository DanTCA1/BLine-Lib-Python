import math

import pytest
from wpimath.kinematics import ChassisSpeeds as ChassisVelocities

from bline.following import TankRateLimiter
from bline.path import DriveDirection


def testPublicUtilitySupportsStraightTravelPivotsAndDirectionChangesWithoutMutatingInputs():
    previous = ChassisVelocities(1.0, 0.0, 0.0)
    requested = ChassisVelocities(4.0, 0.2, 0.0)
    forward = TankRateLimiter.limit(
        requested,
        previous,
        0.02,
        3.0,
        6.0,
        4.0,
        5.0,
        DriveDirection.FORWARD
    )
    
    assert forward.vx == pytest.approx(1.06)
    assert forward.vy == 0.0
    assert forward.omega == 0.0
    assert requested.vx == 4.0
    assert requested.vy == 0.2
    assert previous.vx == 1.0
    
    reverse = TankRateLimiter.limit(
        ChassisVelocities(-4.0, 0.0, 0.0),
        previous,
        0.02,
        3.0,
        6.0,
        4.0,
        5.0,
        DriveDirection.BACKWARD
    )
    assert (
        reverse.vx == pytest.approx(0.94)
    ), "Changing direction must brake, not instantly reverse"
    
    pivot = TankRateLimiter.limit(
        ChassisVelocities(0.0, 0.0, 5.0),
        ChassisVelocities(),
        0.02,
        3.0,
        6.0,
        4.0,
        5.0,
        DriveDirection.FORWARD
    )
    assert pivot.vx == 0.0
    assert pivot.omega == pytest.approx(0.12)

def testPublicUtilityRejectsInputsThatCannotDefineAFiniteStep():
    zero = ChassisVelocities()
    with pytest.raises(ValueError):
        TankRateLimiter.limit(
            zero,
            zero,
            0.0,
            3.0,
            6.0,
            4.0,
            5.0,
            DriveDirection.FORWARD
        )
    
    with pytest.raises(ValueError):
        TankRateLimiter.limit(
            zero,
            zero,
            0.02,
            math.nan,
            6.0,
            4.0,
            5.0,
            DriveDirection.FORWARD
        )
    
    with pytest.raises(ValueError):
        TankRateLimiter.limit(
            ChassisVelocities(math.nan, 0.0, 0.0),
            zero,
            0.02,
            3.0,
            6.0,
            4.0,
            5.0,
            DriveDirection.FORWARD
        )
