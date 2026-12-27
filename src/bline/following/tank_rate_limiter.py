"""Jointly limits signed forward speed and turn rate without a wheel model.

Compare next field-velocity vectors in the frame of the current heading.
Each candidate respects sqrt(a² + (v omega)²) throughout its linear speed and
turn-rate ramps. At fixed next omega, feasible forward accelerations form a
convex interval; projection onto that heading gives the best speed in it.
A bounded angular search approximates the closest vector, without turn
priority or reducing the speed request to accommodate a requested turn.

This one-step objective is deliberately local: at a saturated corner it
may hold motion instead of temporarily steering away from the request to
make room for braking. Guidance, not a hidden limiter policy, owns the request.
"""
import math
from dataclasses import dataclass
from typing import Final

from wpimath import ChassisVelocities

from bline._utils import clamp
from bline.path import DriveDirection

_ANGULAR_INTERVALS: Final[int] = 16
_REFINEMENTS: Final[int] = 3
_INTERVAL_ITERATIONS: Final[int] = 40
# Inner speed-bound uncertainty, not a score deadband or a constraint allowance.
_SPEED_PRECISION: Final[float] = 0.005
_STEP_PRECISION_FRACTION: Final[float] = 0.05
_FEASIBILITY_EPSILON: Final[float] = 1e-10

@dataclass(frozen=True)
class Velocity:
    forward: float
    omega: float

@dataclass(frozen=True)
class Limits:
    acceleration: float
    angularAcceleration: float
    speed: float
    omega: float

@dataclass(frozen=True)
class Result:
    velocity: Velocity
    recovering: bool

@dataclass(frozen=True)
class _Candidate:
    forward: float
    omega: float
    error: float
    turnError: float

def limit(
    desiredSpeeds: ChassisVelocities,
    lastSpeeds: ChassisVelocities,
    dt: float,
    maxTranslationalAccelerationMetersPerSec2: float,
    maxAngularAccelerationRadiansPerSec2: float,
    maxTranslationalVelocityMetersPerSec: float,
    MaxAngularVelocityRadiansPerSec: float,
    direction: DriveDirection
) -> ChassisVelocities:
    """
    Limits a tank drivetrain's requested robot-relative forward speed and turn rate together.
    The caller supplies the previous state and timestep; this utility stores no controller state
    and can be used without a path or either command framework.
    
    ```python
    limited: ChassisVelocities = TankRateLimiter.limit(
        requestedRobotRelative, previousRobotRelative,
        0.02, # seconds
        3.0,  # translational acceleration, m/s² (forward + cornering)
        6.0,  # angular acceleration, rad/s²
        4.0,  # forward/backward speed magnitude, m/s
        5.0,  # turn-rate magnitude, rad/s
        DriveDirection.FORWARD
    )
    # Send limited through the drivetrain's differential-drive kinematics.
    # Use the resulting state as the previous state on the next iteration.
    ```
    
    `vx` is signed forward speed, and `omega` is body turn rate. Input
    `vy` components are ignored and the output `vy` is zero. Neither input is
    modified. Forward/backward selects the allowed request sign, not a different 
    element order or heading. If already moving in the opposite direction, changing
    direction first brakes the existing motion within the acceleration limits.
    
    Translation acceleration includes both forward acceleration and cornering
    acceleration `v * omega`. No track width or wheel limits are used; wheel/motor 
    feasibility remains the drivetrain's responsibility. When the previous state
    exceeds newly lowered limits, the limiter permits its existing excess without 
    increasing it instead of clipping velocity instantly. This local objective does
    not guarantee that every request converges.
    
    Args:
        desiredSpeeds: requested robot-relative velocities 
            (vx in m/s, omega in rad/s)
        lastSpeeds: previous robot-relative velocities in the same units
        dt: elapsed time in seconds, finite and positive
        maxTranslationalAccelerationMetersPerSec2: combined forward/cornering
            acceleration limit
        maxAngularAccelerationRadiansPerSec2: angular acceleration limit
        maxTranslationalVelocityMetersPerSec: forward/backward speed magnitude limit
        maxAngularVelocityRadiansPerSec: turn-rate magnitude limit
        direction: allowed forward/backward request direction
        
    Returns:
        new robot-relative velocities with no lateral component
        
    Raises:
        ValueError: if dt or any limit is not finite and positive, or vx/omega is nonfinite
        TypeError: if either velocity or direction is null
    """

    if desiredSpeeds is None:
        raise TypeError("desiredSpeeds must not be null")
    if lastSpeeds is None:
        raise TypeError("lastSpeeds must not be null")
    if direction is None:
        raise TypeError("direction must not be null")
    
    _positive(dt, "dt")
    _positive(
        maxTranslationalAccelerationMetersPerSec2,
        "maxTranslationalAccelerationMetersPerSec2"
    )
    _positive(
        maxAngularAccelerationRadiansPerSec2,
        "maxAngularAccelerationRadiansPerSec2"
    )
    _positive(
        maxTranslationalVelocityMetersPerSec,
        "maxTranslationalVelocityMetersPerSec"
    )
    _positive(
        MaxAngularVelocityRadiansPerSec,
        "MaxAngularVelocityRadiansPerSec"
    )
    if not (
        math.isfinite(desiredSpeeds.vx)
        and math.isfinite(desiredSpeeds.omega)
        and math.isfinite(lastSpeeds.vx)
        and math.isfinite(lastSpeeds.omega)
    ):
        raise ValueError("Tank velocities require finite vx and omega")
    
    result: Result = _limit(
        Velocity(lastSpeeds.vx, lastSpeeds.omega),
        Velocity(desiredSpeeds.vx, desiredSpeeds.omega),
        Limits(
            maxTranslationalAccelerationMetersPerSec2,
            maxAngularAccelerationRadiansPerSec2,
            maxTranslationalVelocityMetersPerSec,
            MaxAngularVelocityRadiansPerSec
        ),
        dt,
        direction
    )
    
    return ChassisVelocities(result.velocity.forward, 0.0, result.velocity.omega)

def _positive(value: float, name: str):
    if not (math.isfinite(value) and value > 0.0):
        raise ValueError(f"{name} must be finite and positive")

# This function isn't public so I made it private (which it is by default, in java
# package scope). I didn't want to deal with python overloading
def _limit(
    current: Velocity,
    requested: Velocity,
    limits: Limits,
    dt: float,
    direction: DriveDirection
) -> Result:
    if not (dt > 0 and math.isfinite(dt)):
        return Result(current, False)
    
    # Lowered limits cannot instantly remove motion. Allow its current excess
    # while preventing any larger speed or cornering excess.
    reachable: Limits = Limits(
        max(limits.acceleration, abs(current.forward * current.omega)),
        limits.angularAcceleration,
        max(limits.speed, abs(current.forward)),
        max(limits.omega, abs(current.omega))
    )
    recovering: bool = (
        reachable.acceleration > limits.acceleration + _FEASIBILITY_EPSILON
        or reachable.speed > limits.speed + _FEASIBILITY_EPSILON
        or reachable.omega > limits.omega + _FEASIBILITY_EPSILON
    )
    requestedForward: float = clamp(
        requested.forward,
        0 if direction == DriveDirection.FORWARD else -limits.speed,
        limits.speed if direction == DriveDirection.FORWARD else 0
    )
    requestedOmega: float = clamp(
        requested.omega,
        -limits.omega,
        limits.omega
    )
    # Only the independent forward acceleration bound prepares the request.
    # Coupled acceleration is enforced on candidates, never by rescaling it.
    targetForward: float = current.forward + clamp(
        requestedForward - current.forward,
        -limits.acceleration * dt,
        limits.acceleration * dt
    )
    targetAngle: float = (current.omega + requestedOmega) * dt / 2
    targetX: float = targetForward * math.cos(targetAngle)
    targetY: float = targetForward * math.sin(targetAngle)
    low: float = max(
        -reachable.omega,
        current.omega - limits.angularAcceleration * dt
    )
    high: float = min(
        reachable.omega,
        current.omega + limits.angularAcceleration * dt
    )
    # A stationary pivot has no translational vector error to optimize.
    if current.forward == 0 and targetForward == 0:
        return Result(
            Velocity(0, clamp(requestedOmega, low, high)),
            recovering
        )
    
    if (
        requestedOmega >= low 
        and requestedOmega <= high
        and _inside(
            current,
            (targetForward - current.forward) / dt,
            (requestedOmega - current.omega) / dt,
            dt,
            reachable.acceleration
        )
    ):
        return Result(
            Velocity(targetForward, requestedOmega),
            recovering
        )
    
    # Holding the initial state is feasible under the recovery envelope.
    best: _Candidate = _velocityScore(
        current,
        current,
        requestedOmega,
        targetX,
        targetY,
        dt
    )
    samples: list[_Candidate | None] = [None] * (_ANGULAR_INTERVALS + 4)
    first: _Candidate | None = None
    spacing: float = (high - low) / _ANGULAR_INTERVALS
    for i in range(_ANGULAR_INTERVALS + 3):
        omega: float
        if i <= _ANGULAR_INTERVALS:
            omega = low + spacing * i
        elif i == _ANGULAR_INTERVALS + 1:
            omega = clamp(requestedOmega, low, high)
        elif i == _ANGULAR_INTERVALS + 2:
            omega = current.omega
        elif low <= 0 and high >= 0:
            omega = 0
        else:
            continue
        candidate: _Candidate | None = _candidate(
            current,
            omega,
            requestedOmega,
            targetX,
            targetY,
            reachable,
            dt,
            direction
        )
        if candidate is not None:
            samples[i] = candidate
            first = candidate if first is None else _better(first, candidate)
            best = _better(best, candidate)
    
    # Refine two neighborhoods, without assuming a globally unimodal angular
    # objective. At most 20 seeds + 12 refinements are evaluated.
    # Two linear scans select the same neighborhoods without sorting or a
    # growable list. Preserve joint score ordering, including exact ties.
    if first is None:
        first = best
    second: _Candidate | None = None
    for sample in samples:
        if sample is not None and abs(sample.omega - first.omega) > spacing:
            second = sample if second is None else _better(second, sample)
    
    for neighborhood in range(2):
        seed: _Candidate | None = first if neighborhood == 0 else second
        if seed is None:
            continue
        local: _Candidate = seed
        step: float = spacing
        for _ in range(_REFINEMENTS):
            step /= 2
            centre: float = local.omega
            local = _better(
                local,
                _candidate(
                    current,
                    max(low, centre - step),
                    requestedOmega,
                    targetX,
                    targetY,
                    reachable,
                    dt,
                    direction
                )
            )
            local = _better(
                local,
                _candidate(
                    current,
                    min(high, centre + step),
                    requestedOmega,
                    targetX,
                    targetY,
                    reachable,
                    dt,
                    direction
                )
            )
        
        best = _better(best, local)
    
    return Result(
        Velocity(best.forward, best.omega),
        recovering
    )
    
def _candidate(
    current: Velocity,
    omega: float,
    requestedOmega: float,
    targetX: float,
    targetY: float,
    limits: Limits,
    dt: float,
    direction: DriveDirection
) -> _Candidate | None:
    alpha: float = (omega - current.omega) / dt
    minSpeed: float = (
        min(0, current.forward)
        if direction == DriveDirection.FORWARD
        else -limits.speed
    )
    maxSpeed: float = (
        max(0, current.forward)
        if direction == DriveDirection.BACKWARD
        else limits.speed
    )
    # At t=0 the remaining budget bounds a regardless of angular acceleration.
    initialBudget: float = math.sqrt(
        max(0, limits.acceleration ** 2 - (current.forward * current.omega) ** 2)
    )
    low: float = max(-initialBudget, (minSpeed-current.forward) / dt)
    high: float = min(initialBudget, (maxSpeed - current.forward) / dt)
    # At t=dt the budget is a quadratic in forward acceleration a.
    qa: float = 1 + omega ** 2 * dt ** 2
    discriminant: float = (
        limits.acceleration ** 2 * qa - current.forward ** 2 * omega ** 2
    )
    if discriminant < 0:
        return None
    centre: float = -current.forward * omega ** 2 * dt / qa
    radius: float = math.sqrt(discriminant) / qa
    low = max(low, centre - radius)
    high = min(high, centre + radius)
    if low > high:
        return None
    
    angle: float = (current.omega + omega) * dt / 2
    cosine: float = math.cos(angle)
    sine: float = math.sin(angle)
    projectedSpeed = targetX * cosine + targetY * sine
    acceleration: float = clamp((projectedSpeed - current.forward) / dt, low, high)
    if (not _inside(current, acceleration, alpha, dt, limits.acceleration)):
        # Endpoint bounds can miss an interior peak. The full-step peak is
        # convex in a. Find a feasible anchor, then the boundary toward the
        # projection. Zero acceleration need not be feasible for this omega.
        anchor: float = (low + high) / 2
        if (_inside(current, low, alpha, dt, limits.acceleration)):
            anchor = low
        elif (_inside(current, high, alpha, dt, limits.acceleration)):
            anchor = high
        elif (not _inside(current, anchor, alpha, dt, limits.acceleration)):
            left: float = low
            right: float = high
            for _ in range(_INTERVAL_ITERATIONS):
                x: float = left + (right - left) / 3
                y: float = right - (right - left) / 3
                if (
                    _peakAcceleration(current, x, alpha, dt) 
                    < _peakAcceleration(current, y, alpha, dt)
                ):
                    right = y
                else:
                    left = x
            anchor = (left + right) / 2
            if (not _inside(current, anchor, alpha, dt, limits.acceleration)):
                return None
            
        feasible: float = anchor
        infeasible: float = acceleration
        precision: float = min(
            _SPEED_PRECISION / dt,
            _STEP_PRECISION_FRACTION * limits.acceleration
        )
        i = 0
        while i < _INTERVAL_ITERATIONS and abs(feasible - infeasible) > precision:
            midpoint: float = (feasible + infeasible) / 2
            if (_inside(current, midpoint, alpha, dt, limits.acceleration)):
                feasible = midpoint
            else:
                infeasible = midpoint
            i += 1
            
        acceleration = feasible
    
    forward: float = current.forward + acceleration * dt
    if (not _inside(
        current,
        (forward - current.forward) / dt,
        alpha,
        dt,
        limits.acceleration
    )):
        return None
    
    return _score(forward, omega, requestedOmega, targetX, targetY, cosine, sine)

def _velocityScore(
    current: Velocity,
    next: Velocity,
    requestedOmega: float,
    targetX: float,
    targetY: float,
    dt: float
) -> _Candidate:
    angle: float = (current.omega + next.omega) * dt / 2
    return _score(
        next.forward,
        next.omega,
        requestedOmega,
        targetX,
        targetY,
        math.cos(angle),
        math.sin(angle)
    )

def _score(
    forward: float,
    omega: float,
    requestedOmega: float,
    targetX: float,
    targetY: float,
    cosine: float,
    sine: float
) -> _Candidate:
    dx: float = forward * cosine - targetX
    dy: float = forward * sine - targetY
    return _Candidate(
        forward,
        omega,
        dx ** 2 + dy ** 2,
        abs(omega - requestedOmega)
    )

def _better(left: _Candidate, right: _Candidate | None) -> _Candidate:
    if right is None:
        return left
    # Only exact vector-score ties use heading preference. Near-zero motion
    # must not silently switch back to a turn-priority controller.
    if (
        right.error < left.error
        or (
            right.error == left.error
            and right.turnError < left.turnError
        )
    ):
        return right
    return left
    
def _inside(
    current: Velocity,
    a: float,
    alpha: float,
    dt: float,
    maximum: float
) -> bool:
    lateral: float = _peakLateralAcceleration(current, a, alpha, dt)
    bound: float = maximum + _FEASIBILITY_EPSILON
    squaredBound: float = bound ** 2
    # Comparing squared magnitudes avoids a square root at every feasibility
    # check. Retain hypot's overflow handling for unusually large inputs.
    return (
        a ** 2 + lateral ** 2 <= squaredBound
        if math.isfinite(squaredBound)
        else math.hypot(a, lateral) <= bound
    )

def _peakAcceleration(
    current: Velocity,
    a: float,
    alpha: float,
    dt: float
) -> float:
    """Exact maximum over linear speed/turn-rate ramps, including the interior extremum."""
    return math.hypot(a, _peakLateralAcceleration(current, a, alpha, dt))

def _peakLateralAcceleration(
    current: Velocity,
    a: float,
    alpha: float,
    dt: float
) -> float:
    lateral: float = max(
        abs(current.forward * current.omega),
        abs((current.forward + a * dt) * (current.omega + alpha * dt))
    )
    quadratic: float = a * alpha
    if quadratic != 0:
        t: float = -(a * current.omega + alpha * current.forward) / (2 * quadratic)
        if t > 0 and t < dt:
            lateral = max(
                lateral,
                abs((current.forward + a * t) * (current.omega + alpha * t))
            )
    
    return lateral
