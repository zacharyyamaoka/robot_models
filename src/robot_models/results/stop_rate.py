from dataclasses import dataclass

from robot_msgs import Msg

from ._result import _Result


@dataclass(frozen=True, eq=False, repr=False)
class StopRate(_Result, Msg):
    """Bus stops and attempted exchanges, including stopped exchanges."""

    stops: int = 0
    exchanges: int = 0

    @property
    def rate(self) -> float | None:
        """Fraction of attempted exchanges stopped, or None without exchanges."""
        return self.stops / self.exchanges if self.exchanges else None
