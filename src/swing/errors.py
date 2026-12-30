"""Every error Swing raises on purpose."""


class SwingError(Exception):
    """Base class. Catch this to catch them all."""


class ConfigError(SwingError):
    """The mission file is wrong."""


class PreflightError(SwingError):
    """The drone is not allowed to take off. `problems` lists every reason."""

    def __init__(self, problems: list[str]) -> None:
        super().__init__("not safe to take off:\n" + "\n".join(f"  - {p}" for p in problems))
        self.problems = problems


class Refused(SwingError):
    """A move or a command broke a safety or security rule."""


class DriverError(SwingError):
    """The vehicle did not do what it was told, or could not be reached."""
