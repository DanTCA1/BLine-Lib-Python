import math
from dataclasses import dataclass
from typing import Final, final

from wpimath.controller import PIDController
from wpimath.geometry import Pose2d, Translation2d

from bline._utils import clamp
from bline.following import TranslationProgress
from bline.path import PreparedPath


@final
class TranslationGuidance:
    """
    Combines distance and cross-track feedback into the field-relative velocity
    requested by either drivetrain.
    """

    @dataclass
    class Result:
        vx: float
        vy: float
        rawSpeed: float
        clampedSpeed: float
        speed: float
        minimumApplied: bool
        crossTrackOutput: float
    
    _distance: Final[PIDController]
    _crossTrack: Final[PIDController]
    
    def __init__(
        self,
        distance: PIDController,
        crossTrack: PIDController
    ) -> None:
        self._distance = distance
        self._crossTrack = crossTrack  
    
    def reset(self, toleranceMeters: float) -> None:
        self._distance.reset()
        self._crossTrack.reset()
        self._distance.setTolerance(toleranceMeters)
        self._crossTrack.setTolerance(toleranceMeters)
    
    def calculate(
        self,
        pose: Pose2d,
        target: Translation2d,
        remaining: float,
        track: TranslationProgress.CrossTrack,
        limits: PreparedPath.TranslationLimits,
        applyMinimum: bool
    ) -> Result:
        bearing: float = math.atan2(target.y - pose.y, target.x - pose.x)
        raw: float = -self._distance.calculate(remaining, 0.0)
        # Bound the distance request before adding CTE,
        # so it cannot overwhelm that correction.
        clamped: float = clamp(
            raw,
            -limits.maxVelocityMetersPerSec,
            limits.maxVelocityMetersPerSec
        )
        speed: float = self.minimumMagnitude(
            clamped,
            limits.minVelocityMetersPerSec,
            limits.maxVelocityMetersPerSec,
            remaining,
            applyMinimum
        )
        # CTE is intentionally not clamped here. The final vector goes through the chassis limiter.
        # Correct toward the line along the segment normal, independent of that target bearing.
        normal: Translation2d = track.leftNormal
        correction: float = (
            0 
            if normal.norm() == 0 
            else -self._crossTrack.calculate(track.errorMeters, 0.0)
        )
        vx: float = speed * math.cos(bearing) - correction * normal.x
        vy: float = speed * math.sin(bearing) - correction * normal.y
        return self.Result(
            vx,
            vy,
            raw,
            clamped,
            speed,
            abs(speed) > abs(clamped) + 1e-9,
            correction
        )
    
    @staticmethod
    def minimumMagnitude(
        value: float,
        minimum: float,
        maximum: float,
        directionWhenZero: float,
        enabled: bool
    ) -> float:
        if not enabled or minimum <= 0:
            return value
        bounded: float = min(minimum, maximum) if maximum > 0 else minimum
        if abs(value) >= bounded:
            return value
        sign: float = math.copysign(1.0, value) if value != 0 else directionWhenZero
        return (1 if sign == 0 else sign) * bounded
            
