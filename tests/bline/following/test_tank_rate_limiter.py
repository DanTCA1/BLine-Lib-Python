import math
import random

import pytest
from wpimath.kinematics import ChassisSpeeds as ChassisVelocities

from bline._utils import clamp
from bline.following import TankRateLimiter
from bline.path import DriveDirection


def vectorError(
    initial: TankRateLimiter.Velocity,
    next: TankRateLimiter.Velocity,
    targetSpeed: float,
    targetOmega: float,
    dt: float
) -> float:
    targetAngle: float = (initial.omega + targetOmega) / 2.0 * dt
    angle: float = (initial.omega + next.omega) / 2.0 * dt
    return (
        (next.forward * math.cos(angle) - targetSpeed * math.cos(targetAngle)) ** 2
        + (next.forward * math.sin(angle) - targetSpeed * math.sin(targetAngle)) ** 2
    )

def testBoundsTheWholeStepWhileSteeringAndBrakingInEitherDirection():
    rng = random.Random(2027)
    for trial in range(1000):
        budget = rng.uniform(0.01, 10.0)
        limits = TankRateLimiter.Limits(
            budget,
            4.0,
            3.5,
            2.5
        )
        v = rng.uniform(-3.5, 3.5)
        maxW = min(2.5, budget / max(1e-9, abs(v)))
        w = rng.uniform(-maxW, maxW)
        current = TankRateLimiter.Velocity(v, w)
        request = TankRateLimiter.Velocity(
            rng.uniform(-5.0, 5.0),
            random.uniform(-8.0, 8.0)
        )
        direction = [
            DriveDirection.FORWARD,
            DriveDirection.BACKWARD
        ][trial % 2]
        dt = [
            0.005,
            0.02,
            0.04
        ][trial % 3]
        
        result = TankRateLimiter.limit(
            ChassisVelocities(request.forward, 0.0, request.omega),
            ChassisVelocities(current.forward, 0.0, current.omega),
            dt,
            limits.acceleration,
            limits.angularAcceleration,
            limits.speed,
            limits.omega,
            direction
        )
        nextV = result.vx
        nextW = result.omega
        
        assert abs(nextV) <= 3.5 + 1e-8
        assert abs(nextW) <= 2.5 + 1e-8
        assert abs(nextW - w) <= 4.0 * dt + 1e-8
        if direction == DriveDirection.FORWARD:
            assert nextV >= min(0, v) - 1e-8
        else:
            assert nextV <= max(0, v) + 1e-8
        
        acceleration = (nextV - v) / dt
        # Independently sample the actual velocity ramps, rather than assert
        # against the production peak/interval implementation itself.
        for sample in range(101):
            fraction = sample / 100.0
            atV = v + (nextV - v) * fraction
            atW = w + (nextW - w) * fraction
            assert (
                math.hypot(acceleration, atV * atW) <= budget + 1e-7
            ), "Full-step acceleration budget"

@pytest.mark.parametrize("budget", [0.05, 0.5, 2, 10])
@pytest.mark.parametrize("direction", [member for member in DriveDirection])
def testApproachesTheAccelerationBoundaryFromBelowWithinUsefulPrecision(
    budget,
    direction
):
    # Almost constant turn rate with increasing speed: the maximum occurs
    # at the end of the step. Solve that quadratic independently, so an
    # over-conservative limiter (including always holding speed) fails too.
    dt = 0.02
    sign = 1.0 if direction == DriveDirection.FORWARD else -1.0
    speed = math.sqrt(budget)
    omega = speed / 2.0
    
    current = TankRateLimiter.Velocity(sign * speed, omega)
    limits = TankRateLimiter.Limits(budget, 1e-8, 100, 100)
    result = TankRateLimiter._limit(
        current,
        TankRateLimiter.Velocity(sign * 100, omega),
        limits,
        dt,
        direction
    ).velocity
    
    w = result.omega
    qa = 1 + (w * dt) ** 2
    qb = 2 * w**2 * speed * dt
    qc = w**2 * speed**2 - budget**2
    optimum = (-qb + math.sqrt(qb**2 - 4 * qa * qc)) / (2 * qa)
    actual = sign * (result.forward - current.forward) / dt
    assert (
        actual <= optimum + 1e-8
    ), "Stay on the feasible side of the boundary"
    assert (
        optimum - actual <= min(0.02, budget * 0.01) + 1e-8
    ), "Boundary uncertainty must respect both absolute and relative precision"

@pytest.mark.parametrize("direction", [member for member in DriveDirection])
def testKeepsTheUnmodifiedRequestAtASaturatedCornerRatherThanAddingABrakingPolicy(
    direction
):
    sign = 1.0 if direction == DriveDirection.FORWARD else -1.0
    current = TankRateLimiter.Velocity(sign * 2.0, 1.0)
    request = TankRateLimiter.Velocity(sign * 2.0, 2.0)
    limits = TankRateLimiter.Limits(2.0, 4.0, 3.5, 2.5)
    first = TankRateLimiter._limit(current, request, limits, 0.02, direction).velocity
    
    assert (
        current.forward == pytest.approx(first.forward)
    ), "No braking budget at the initial boundary"
    # Every lower omega makes the next vector farther from the unchanged
    # request. This documents the local objective's saturation limitation.
    assert current.omega == pytest.approx(first.omega)

@pytest.mark.parametrize("sign", [-1.0, 1.0])
def testTradesSomeTurnErrorForABetterJointVelocityVectorInBothDirections(
    sign
):
    dt = 0.02
    current = TankRateLimiter.Velocity(sign, 0.9)
    request = TankRateLimiter.Velocity(sign * 2.0, 1.0)
    limits = TankRateLimiter.Limits(2.0, 4.0, 3.5, 2.5)
    next = TankRateLimiter._limit(
        current,
        request,
        limits,
        dt,
        DriveDirection.FORWARD if sign > 0 else DriveDirection.BACKWARD
    ).velocity
    
    # Independent endpoint quadratic for the turn-priority choice 0.98.
    # Speed and omega both grow, so its peak is at the end of the step.
    w = 0.98
    qa = 1 + (w * dt) ** 2
    a = (-w**2 * dt + math.sqrt(4 * qa - w**2)) / qa
    turnFirst = TankRateLimiter.Velocity(sign * (1 + a * dt), w)
    
    assert abs(next.omega - 1.0) > abs(w - 1.0)
    assert (
        vectorError(current, next, sign * 1.04, 1.0, dt)
        < 0.8 * vectorError(current, turnFirst, sign * 1.04, 1.0, dt)
    )

@pytest.mark.parametrize("sign", [-1.0, 1.0])
@pytest.mark.parametrize("speed", [1, 1e-10])
def testAcceptsFeasibleRequestsWithoutCoupledPreprocessingIncludingNearZeroMotion(
    sign,
    speed
):
    limits = TankRateLimiter.Limits(2.0, 4.0, 3.5, 2.5)
    current = TankRateLimiter.Velocity(sign * speed, 0.9)
    request = TankRateLimiter.Velocity(sign * speed, 0.95)
    assert (
        request == TankRateLimiter._limit(
            current,
            request,
            limits,
            0.02,
            DriveDirection.FORWARD if sign > 0 else DriveDirection.BACKWARD
        ).velocity
    )

@pytest.mark.parametrize("input", [
    [1, 0.9, 2, 1],
    [1.5, 1, 0, 2],
    [-0.7, -1, -3, 2],
    [0.01, 0.5, 2, -2],
    # Braking while omega grows can peak inside the step. Exercise
    # the approximate boundary search, including its reverse image.
    [0.4735901723, 0.2965434234, 0, 1.4188258514, 8.8176341472, 17.5766770437],
    [-0.4735901723, 0.2965434234, 0, 1.4188258514, 8.8176341472, 17.5766770437]
])
def testJointScoreApproachesAnIndependentDenseVelocityGrid(
    input
):
    v = input[0]
    w = input[1]
    dt = 0.02
    budget = input[4] if len(input) > 4 else 2.0
    angularAcceleration = input[5] if len(input) > 4 else 4.0
    
    current = TankRateLimiter.Velocity(v, w)
    request = TankRateLimiter.Velocity(input[2], input[3])
    limits = TankRateLimiter.Limits(budget, angularAcceleration, 3.5, 2.5)
    direction = DriveDirection.FORWARD if v >= 0 else DriveDirection.BACKWARD
    actual = TankRateLimiter._limit(current, request, limits, dt, direction).velocity
    target = v + clamp(input[2] - v, -budget * dt, budget * dt)
    
    reference = math.inf
    for vi in range(321):
        a = budget * (2.0 * vi / 320.0 - 1.0)
        nextV = v + a * dt
        if v * nextV < 0:
            continue
        
        for wi in range(321):
            nextW = w + angularAcceleration * dt * (2.0 * wi / 320.0 - 1.0)
            error = vectorError(
                current,
                TankRateLimiter.Velocity(nextV, nextW),
                target,
                input[3],
                dt
            )
            if error >= reference:
                continue
            
            feasible = True
            for sample in range(101):
                f = sample / 100.0
                if math.hypot(a, (v + a * dt * f) * (w + (nextW - w) * f)) > budget:
                    feasible = False
                    break
            
            if feasible:
                reference = error
    
    assert math.isfinite(reference)
    assert (
        math.sqrt(vectorError(current, actual, target, input[3], dt))
        <= math.sqrt(reference) + (0.005 if len(input) > 4 else 0.00005)
    ), "Joint vector error versus dense reference"

def testRecoversLoweredLimitsWithoutInstantlyClippingExistingMotion():
    current = TankRateLimiter.Velocity(4.0, 1.0)
    limits = TankRateLimiter.Limits(2.0, 3.0, 3.0, 0.8)
    for _ in range(200):
        result = TankRateLimiter._limit(
            current,
            TankRateLimiter.Velocity(0.0, 0.0),
            limits,
            0.02,
            DriveDirection.FORWARD
        )
        assert (
            abs(result.velocity.forward - current.forward)
            <= max(2, abs(current.forward * current.omega)) * 0.02 + 1e-8
        )
        assert abs(result.velocity.omega - current.omega) <= 0.06 + 1e-8
        assert abs(result.velocity.forward) <= abs(current.forward) + 1e-8
        assert abs(result.velocity.omega) <= abs(current.omega) + 1e-8
        current = result.velocity
    
    assert current.forward == pytest.approx(0.0)
    assert current.omega == pytest.approx(0.0)

def testTurningInPlaceUsesAngularSlewAndZeroTimeHoldsThePreviousCommand():
    limits = TankRateLimiter.Limits(2.0, 4.0, 3.5, 2.5)
    stopped = TankRateLimiter.Velocity(0.0, 0.0)
    requested = TankRateLimiter.Velocity(0.0, 2.0)
    assert (
        stopped == TankRateLimiter._limit(
            stopped,
            requested,
            limits,
            0.0,
            DriveDirection.FORWARD
        ).velocity
    )
    step = TankRateLimiter._limit(
        stopped,
        requested,
        limits,
        0.02,
        DriveDirection.FORWARD
    ).velocity
    assert step.forward == pytest.approx(0.0)
    assert step.omega == pytest.approx(0.08)
