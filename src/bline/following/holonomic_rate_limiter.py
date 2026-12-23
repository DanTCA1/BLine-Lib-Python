"""Limits translation and angular velocity for swerve and mecanum drivetrains.

This class provides acceleration limiting for both translational and rotational
velocities in field-relative coordinates. The robot's wheel/motor control remains
responsible for achieving these requested chassis velocities.

The limiter operates in two phases:
 - Velocity limiting: Clamps the desired speeds to maximum allowed velocities
 - Acceleration limiting: Limits the rate of change from the previous velocity state


Example usage:
```python
limited: ChassisVelocities = HolonomicRateLimiter.limit(
    desiredSpeeds,
    lastSpeeds,
    0.02,  # 20ms loop time
    4.0,   # max translational acceleration (m/s²)
    8.0,   # max angular acceleration (rad/s²)
    5.0,   # max translational velocity (m/s)
    math.pi * 2  # max angular velocity (rad/s)
)
```
"""

import math

from wpimath import ChassisVelocities


def limit(
    desiredSpeeds: ChassisVelocities,
    lastSpeeds: ChassisVelocities,
    dt: float,
    maxTranslationalAccelerationMetersPerSec2: float,
    maxAngularAccelerationRadiansPerSec2: float,
    maxTranslationalVelocityMetersPerSec: float,
    maxAngularVelocityRadiansPerSec: float
):
    """Limits the chassis speeds to respect both velocity and acceleration constraints.
    
    This method first applies velocity limits to clamp the desired speeds, then 
    applies acceleration limits based on the time delta and previous speeds. The 
    acceleration limiting preserves the direction of the desired velocity change 
    while constraining its magnitude.
    
    If `dt <= 0`, only velocity limiting is applied and acceleration limiting is skipped.
    
    Args:
        desiredSpeeds: The target chassis speeds to achieve. This object may be 
            modified if velocity limiting is applied.
        lastSpeeds: The chassis speeds from the previous control loop iteration.
        dt: The time delta since the last call, in seconds. Used for acceleration 
            calculations. If zero or negative, only velocity limiting is applied.
        maxTranslationalAccelerationMetersPerSec2: The maximum allowed translational 
            acceleration in meters per second squared. Must be positive.
        maxAngularAccelerationRadiansPerSec2: The maximum allowed angular 
            acceleration in radians per second squared. Must be positive.
        maxTranslationalVelocityMetersPerSec: The maximum allowed translational 
            velocity in meters per second. Both velocity maxima must be positive 
            to enable velocity limiting.
        maxAngularVelocityRadiansPerSec: The maximum allowed angular velocity in 
            radians per second. Both velocity maxima must be positive to enable 
            velocity limiting.
    
    Returns:
        A new `ChassisVelocities` object with velocities constrained to the 
        specified limits. If the previous speed exceeds a newly lowered maximum, 
        it approaches that maximum through acceleration limiting instead of 
        jumping immediately to it.
    """
    
    if (
        maxTranslationalVelocityMetersPerSec > 0 
        and maxAngularVelocityRadiansPerSec > 0
    ):
        desiredVelocity: float = math.hypot(
            desiredSpeeds.vx,
            desiredSpeeds.vy
        )
        if desiredVelocity > maxTranslationalVelocityMetersPerSec:
            scaleFactor: float = maxTranslationalVelocityMetersPerSec / desiredVelocity
            desiredSpeeds = ChassisVelocities(
                desiredSpeeds.vx * scaleFactor,
                desiredSpeeds.vy * scaleFactor,
                desiredSpeeds.omega
            )
        
        desiredSpeeds.omega = math.max(
            -maxAngularVelocityRadiansPerSec,
            math.min(
                maxAngularVelocityRadiansPerSec,
                desiredSpeeds.omega
            )
        )
    
    if dt <= 0:
        return desiredSpeeds
    
    desiredAcceleration: float = math.hypot(
        desiredSpeeds.vx - lastSpeeds.vx,
        desiredSpeeds.vy - lastSpeeds.vy
    ) / dt
    
    obtainableAcceleration: float = math.max(
        0,
        math.min(
            maxTranslationalAccelerationMetersPerSec2,
            desiredAcceleration
        )
    )
    
    theta: float = math.atan2(
        desiredSpeeds.vy - lastSpeeds.vy,
        desiredSpeeds.vx - lastSpeeds.vx
    )
    
    desiredOmegaAcceleration: float = (desiredSpeeds.omega - lastSpeeds.omega) / dt
    
    obtainableOmegaAcceleration: float = math.max(
        -maxAngularAccelerationRadiansPerSec2,
        math.min(
            maxAngularAccelerationRadiansPerSec2,
            desiredOmegaAcceleration
        )
    )
    
    return ChassisVelocities(
        lastSpeeds.vx + math.cos(theta) * obtainableAcceleration * dt,
        lastSpeeds.vy + math.sin(theta) * obtainableAcceleration * dt,
        lastSpeeds.omega + obtainableOmegaAcceleration * dt
    )
