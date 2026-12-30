class TeleoperationError(RuntimeError):
    """Base error for production teleoperation failures."""


class ConfigurationError(TeleoperationError):
    """Raised when a selected application or hardware profile is invalid."""


class MappingError(TeleoperationError):
    """Raised when a camera pixel cannot map to the requested robot plane."""


class RobotUnavailableError(TeleoperationError):
    """Raised when live robot state or command infrastructure is unavailable."""
