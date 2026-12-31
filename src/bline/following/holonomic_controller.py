import math
from typing import final

from wpimath.geometry import Rotation2d
from wpimath.kinematics import ChassisSpeeds as ChassisVelocities

from bline.following import HolonomicRateLimiter
from bline.path import PreparedPath


@final
class HolonomicController:
    """
    Keeps field-relative command history for swerve and mecanum;
    robot I/O remains robot-relative.
    """

    _command: ChassisVelocities
    
    def __init__(
        self,
        measured: ChassisVelocities,
        heading: Rotation2d
    ) -> None:
        self._command = ChassisVelocities.fromRobotRelativeSpeeds(measured, heading)
    
    def limit(
        self,
        vx: float,
        vy: float,
        omega: float,
        dt: float,
        translation: PreparedPath.TranslationLimits,
        rotation: PreparedPath.RotationLimits,
        atPosition: bool,
        atHeading: bool,
        overrideActive: bool,
        bypassRotation: bool
    ) -> ChassisVelocities:
        self._command = HolonomicRateLimiter.limit(
            ChassisVelocities(vx, vy, omega),
            self._command,
            dt,
            translation.maxAccelerationMetersPerSec2,
            math.radians(rotation.maxAccelerationDegPerSec2),
            translation.maxVelocityMetersPerSec,
            math.radians(rotation.maxVelocityDegPerSec)
        )
        
        if atPosition:
            self._command.vx = 0.0
            self._command.vy = 0.0
            if not overrideActive and atHeading:
                self._command.omega = 0.0
        
        if bypassRotation:
            self._command.omega = omega
        
        return self._command

    def robotRelativeCommand(
        self,
        heading: Rotation2d
    ) -> ChassisVelocities:
        return ChassisVelocities.fromFieldRelativeSpeeds(self._command, heading)
    
    def stop(self) -> None:
        self._command = ChassisVelocities()
