"""The two named errors a generic part raises (PEP 0006)."""

from __future__ import annotations


class OutsideRange(ValueError):
    """An override outside the parameter's reasonable range; pass allow_outside=True to mean it."""


class UnknownParameter(KeyError):
    """A name that is not one of the type's own parameters."""

    def __str__(self) -> str:  # WHY: KeyError quotes its message; this one is a sentence
        return str(self.args[0]) if self.args else ""


__all__ = ["OutsideRange", "UnknownParameter"]
