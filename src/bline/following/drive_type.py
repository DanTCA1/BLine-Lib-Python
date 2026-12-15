import enum


class DriveType(enum.Enum):
    """Drivetrain model selected by robot code, independent of editor preview settings."""
    
    SWERVE = enum.auto()
    """Independent field translation and body rotation."""
    
    TANK = enum.auto()
    """Forward velocity and body rotation, with no sideways velocity."""
    
    MECANUM = enum.auto()
    """Holonomic translation with one shared linear acceleration budget."""
