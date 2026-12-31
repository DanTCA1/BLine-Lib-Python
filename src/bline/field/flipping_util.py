"""
Utility class for flipping positions/rotations to the other side of the field.

This is a port of the FlippingUtil class from Pathplanner (Java),
licensed under the MIT License (Copyright (c) mjansen4857 / PathPlanner contributors).
Original source: https://github.com/mjansen4857/pathplanner/blob/main/pathplannerlib/src/main/java/com/pathplanner/lib/util/FlippingUtil.java
"""

import enum

from wpimath.geometry import Pose2d, Rotation2d, Translation2d
from wpimath.kinematics import ChassisSpeeds as ChassisVelocities


class FieldSymmetry(enum.Enum):
    """Enum representing the different types of field symmetry"""
    
    kRotational = enum.auto()
    """Field is rotationally symmetric. i.e. the red alliance side is the blue alliance side rotated by 180 degrees."""
    
    kMirrored = enum.auto()
    """Field is mirrored vertically over the center of the field"""

symmetryType = FieldSymmetry.kRotational
"""The type of symmetry for the current field"""

fieldSizeX = 16.54
"""The X size or length of the current field in meters"""

fieldSizeY = 8.07
"""The Y size or width of the current field in meters"""

def flipFieldPosition(pos: Translation2d) -> Translation2d:
    """Flip a field position to the other side of the field, maintaining a blue alliance origin

    Args:
        pos: The position to flip

    Returns:
        The flipped position
    """
    if symmetryType == FieldSymmetry.kMirrored:
        return Translation2d(fieldSizeX - pos.x, pos.y)
    
    # Rotational symmetry
    return Translation2d(fieldSizeX - pos.x, fieldSizeY - pos.y)

def FlipFieldRotation(rotation: Rotation2d) -> Rotation2d:
    """Flip a field rotation to the other side of the field, maintaining a blue alliance origin

    Args:
        rotation: The rotation to flip

    Returns:
        The flipped rotation
    """
    if symmetryType == FieldSymmetry.kMirrored:
        return Rotation2d.fromDegrees(180) - rotation
    
    # Rotational symmetry
    return rotation - Rotation2d.fromDegrees(180)

def flipFieldPose(pose: Pose2d) -> Pose2d:
    """Flip a field pose to the other side of the field, maintaining a blue alliance origin

    Args:
        pose: The pose to flip

    Returns:
        The flipped pose
    """
    return Pose2d(flipFieldPosition(pose.translation()), FlipFieldRotation(pose.rotation()))

def mirrorFieldPosition(pos: Translation2d) -> Translation2d:
    """
    Mirror a field position across the field width centerline, maintaining a blue alliance origin.
    
    This performs `y -> fieldSizeY - y` while leaving `x` unchanged.

    Args:
        pos: The position to mirror

    Returns:
        The mirrored position
    """
    return Translation2d(pos.x, fieldSizeY - pos.y)

def mirrorFieldRotation(rotation: Rotation2d) -> Rotation2d:
    """
    Mirror a field rotation across the field width centerline, maintaining a blue alliance origin.
    
    This performs `theta -> -theta`.

    Args:
        rotation: The rotation to mirror
        
    Returns:
        The mirrored rotation
    """
    return Rotation2d.fromDegrees(-rotation.degrees())

def mirrorFieldPose(pose: Pose2d) -> Pose2d:
    """Mirror a field pose across the field width centerline, maintaining a blue alliance origin.

    Args:
        pose: The pose to mirror
        
    Returns:
        The mirrored pose
    """
    return Pose2d(mirrorFieldPosition(pose.translation()), mirrorFieldRotation(pose.rotation()))

def flipFieldSpeeds(fieldSpeeds: ChassisVelocities) -> ChassisVelocities:
    """Flip field-relative speeds to the other side of the field, maintaining a blue alliance origin

    Args:
        fieldSpeeds: Field relative chassis speeds

    Returns:
        Flipped speeds
    """
    if symmetryType == FieldSymmetry.kMirrored:
        return ChassisVelocities(-fieldSpeeds.vx, fieldSpeeds.vy, -fieldSpeeds.omega)
    
    # Rotational symmetry
    return ChassisVelocities(-fieldSpeeds.vx, -fieldSpeeds.vy, fieldSpeeds.omega)

def flipFeedforwards(feedforwards: list[float]) -> list[float]:
    """Flip an array of drive feedforwards for the other side of the field. Only does anything if
    mirrored symmetry is used

    Args:
        feedForwards: Array of drive feedforwards

    Returns:
        Flipped feed forwards
    """
    if symmetryType == FieldSymmetry.kMirrored:
        if len(feedforwards) == 4:
            return [feedforwards[1], feedforwards[0], feedforwards[3], feedforwards[2]]
        elif len(feedforwards) == 2:
            return [feedforwards[1], feedforwards[0]]
        return feedforwards
    
    # Rotational symmetry
    return feedforwards

def flipFeedforwardXs(feedforwardXs: list[float]) -> list[float]:
    """Flip an array of drive feedforward X values for the other side of the field. Only does anything if
    mirrored symmetry is used

    Args:
        feedforwardXs: Array of drive feedforward X values
    
    Returns:
        The flipped feedforward X components
    """
    return flipFeedforwards(feedforwardXs)

def flipFeedForwardYs(feedforwardYs: list[float]) -> list[float]:
    """Flip an array of drive feedforward Y values for the other side of the field. Only does anything if
    mirrored symmetry is used

    Args:
        feedforwardYs: Array of drive feedforward Y values
    Returns:
        The flipped feedforward Y components
    """
    
    flippedFeedforwardYs: list[float] = flipFeedforwards(feedforwardYs)
    if symmetryType == FieldSymmetry.kMirrored:
        return [-y for y in flippedFeedforwardYs]
    
    # Rotational symmetry
    return flippedFeedforwardYs
