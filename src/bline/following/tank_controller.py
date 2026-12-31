import math
from dataclasses import dataclass
from typing import final

import wpimath
from wpimath.geometry import Pose2d
from wpimath.kinematics import ChassisSpeeds as ChassisVelocities

from bline.following import TankRateLimiter
from bline.path import DriveDirection


@final
class TankController:
    """Converts field-relative guidance into forward travel or final-heading alignment."""

    @dataclass(frozen=True)
    class Target:
        forward: float
        heading: float
        steer: bool
        stopTranslation: bool
        
    _command: TankRateLimiter.Velocity
    
    def __init__(self, initialMeasured: ChassisVelocities) -> None:
        self._command = TankRateLimiter.Velocity(
            initialMeasured.vx, initialMeasured.omega
        )
        
    def target(
        self,
        fieldVx: float,
        fieldVy: float,
        pose: Pose2d,
        atFinalPosition: bool,
        finalHeading: float | None,
        headingTolerance: float,
        direction: DriveDirection
    ) -> Target:
        if atFinalPosition:
            heading: float = finalHeading or pose.rotation().radians()
            steer: bool = abs(
                wpimath.angleModulus(heading - pose.rotation().radians())
            ) > headingTolerance
            return self.Target(0, heading, steer, True)
        
        magnitude: float = math.hypot(fieldVx, fieldVy)
        heading: float = (
            math.atan2(fieldVy, fieldVx)
            + (
                math.pi
                if direction == DriveDirection.BACKWARD
                else 0
            )
            if magnitude > 1e-9
            else pose.rotation().radians()
        )
        alignment: float = max(
            0.0,
            math.cos(wpimath.angleModulus(heading - pose.rotation().radians()))
        )
        
        return self.Target(
            magnitude * alignment
                * (-1 if direction == DriveDirection.BACKWARD else 1),
            heading,
            magnitude > 1e-9,
            False
        )
    
    def limit(
        self,
        target: Target,
        omega: float,
        limits: TankRateLimiter.Limits,
        dt: float,
        direction: DriveDirection
    ) -> TankRateLimiter.Result:
        # Arrival is a positional handoff: translation stops immediately while heading
        # continues through the angular limiter. Sensor settling is not a prerequisite.
        if target.stopTranslation:
            self._command = TankRateLimiter.Velocity(0, self._command.omega)
        result: TankRateLimiter.Result = TankRateLimiter._limit(
            self._command,
            TankRateLimiter.Velocity(target.forward, omega),
            limits,
            dt,
            direction
        )
        self._command = result.velocity
        return result
    
    def stop(self) -> None:
        self._command = TankRateLimiter.Velocity(0, 0)
    
    def overrideOmega(self, omega: float) -> None:
        self._command = TankRateLimiter.Velocity(self._command.forward, omega)
    
    def commandedVelocity(self) -> TankRateLimiter.Velocity:
        return self._command
