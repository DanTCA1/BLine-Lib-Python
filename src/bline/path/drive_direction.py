import enum
from enum import Enum


class DriveDirection(Enum):
    """
    Which end of a tank robot leads along the authored path;
    element order is unchanged.
    """
    
    FORWARD = enum.auto()
    """Drive towards targets with the front of the robot leading."""
    
    BACKWARD = enum.auto()
    """Drive towards targets with the back of the robot leading."""
