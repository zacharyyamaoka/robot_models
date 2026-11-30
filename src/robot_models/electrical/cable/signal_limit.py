"""SignalLimit: a link standard's cited maximum cable length, optionally per bit rate."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True, kw_only=True)
class SignalLimit:
    """The longest cable a link standard allows: `max_length` in m, or one length per bit rate (bit/s → m).

    A bit rate between two tabulated rates takes the faster rate's (shorter) length; one above the fastest has no
    cited limit and is refused, never extrapolated.
    """

    standard: str            # what the limit is for: "USB 2.0", "100BASE-TX", "CAN (arbitration rate)"
    source: str              # the cited work and where in it
    max_length: float | None = None                     # m, when the limit does not depend on the bit rate
    length_by_bit_rate: tuple[tuple[float, float], ...] = ()  # ((bit/s, m), ...)

    def __post_init__(self) -> None:
        if (self.max_length is None) == (not self.length_by_bit_rate):
            raise ValueError(f"{self.standard}: give max_length or length_by_bit_rate, exactly one")

    def length_at(self, bit_rate: float | None = None) -> float:
        """The longest cable in m at `bit_rate` (bit/s; required when the limit depends on it)."""
        if self.max_length is not None:
            return self.max_length
        if bit_rate is None:
            raise ValueError(f"{self.standard}: the length limit depends on the bit rate; pass bit_rate=")
        rows = sorted(self.length_by_bit_rate)  # slowest first
        for rate, length in rows:
            if bit_rate <= rate:
                return length
        raise ValueError(f"{self.standard}: no cited length above {rows[-1][0]:g} bit/s ({self.source})")
