import enum
from enum import Enum


class HandoffMode(Enum):
    """How an intermediate translation target hands control to the next target."""

    RADIUS = enum.auto()
    """Switch when the robot is within the handoff distance of the target."""
    
    PROGRESS = enum.auto()
    """Switch at projected segment progress, retaining the within-radius fallback."""
