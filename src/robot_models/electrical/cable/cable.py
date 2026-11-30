"""Cable: one cable's conductors, insulation and length, and the M1/M2 rungs of the cable ladder run on it.

    from robot_models.electrical.cable import power_pair
    feed = power_pair("arm feed", awg=18, length=2.0, insulation_thickness=0.4e-3, insulation_temperature_rating=80.0)
    feed.voltage_drop(10.0, temperature=60.0)   # V round the pair at 10 A with the copper at 60 °C
    feed.loop_inductance()                      # H, for the L·di/dt spike when a drive's current steps
    feed.ampacity()                             # A, the cited free-air rating with the bundling derate

Conductor heating over time is robot_thermal_performance.wire_thermal (WireThermalParams.from_cable(feed)).
SI units: m, m², Ω, A, V, H; temperatures in °C as cable ratings state them.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from robot_models.electrical.cable import gauge
from robot_models.electrical.cable.signal_limits import BY_KIND

MU_0 = 4e-7 * math.pi  # H/m, the magnetic constant (to 1e-10, which no cable here resolves)
KINDS = ("power_pair", "motor_phase", "can_fd_pair", "thermistor_pair", "usb2", "ethernet_100base_tx", "custom")
# WHY 0.9: the emissivity the IEC 60287 free-air method is built for (Sedaghat & de León 2014, IEEE Trans. Power
# Delivery, doi 10.1109/TPWRD.2013.2296912); a dull PVC or rubber jacket. A shiny or light jacket: set your own.
DEFAULT_EMISSIVITY = 0.9


@dataclass(frozen=True, kw_only=True)
class Cable:
    """One cable: `conductor_count` insulated copper conductors of `cross_section` m², `length` m end to end."""

    name: str
    kind: str                                   # a KINDS word: what the cable carries
    conductor_count: int
    cross_section: float                        # m², one conductor's metal
    length: float                               # m
    insulation_thickness: float                 # m, radial, around one conductor
    insulation_temperature_rating: float        # °C, from the wire's own datasheet (UL style, e.g. 80 or 105)
    insulation_material: str = "pvc"            # a gauge.INSULATION_THERMAL_RESISTIVITY key, or state the resistivity
    insulation_thermal_resistivity: float | None = None  # K·m/W; None: IEC 60287-2-1 Table 1 for the material
    surface_emissivity: float = DEFAULT_EMISSIVITY
    awg: int | None = None                      # the gauge, when it is one (for the cited ampacity table)
    current_carrying_conductors: int | None = None  # bundled loaded conductors where it runs; None: conductor_count
    conductor_material: str = "copper"
    twisted: bool = False

    def __post_init__(self) -> None:
        if self.kind not in KINDS:
            raise ValueError(f"{self.name}: kind {self.kind!r} is not one of {KINDS}")
        if self.conductor_material != "copper":
            raise ValueError(f"{self.name}: only annealed copper has cited constants here (NBS Handbook 100), "
                             f"not {self.conductor_material!r}")
        for field_name in ("cross_section", "length", "insulation_thickness"):
            if not getattr(self, field_name) > 0:
                raise ValueError(f"{self.name}: {field_name} must be > 0")
        if self.conductor_count < 1:
            raise ValueError(f"{self.name}: conductor_count must be at least 1")
        if not 0.0 < self.surface_emissivity <= 1.0:
            raise ValueError(f"{self.name}: surface_emissivity is in (0, 1]")

    # --- M1.resistance ----------------------------------------------------------------------------------------------

    @property
    def resistivity(self) -> float:
        """Ω·m at 20 °C."""
        return gauge.COPPER_RESISTIVITY_20C

    @property
    def temperature_coefficient(self) -> float:
        """1/K above 20 °C."""
        return gauge.COPPER_TEMPERATURE_COEFFICIENT

    def resistance_per_metre(self, temperature: float = 20.0) -> float:
        """Ω/m of one conductor with the copper at `temperature` °C: ρ₂₀/A·(1 + α·(T − 20))."""
        return self.resistivity / self.cross_section * (1.0 + self.temperature_coefficient * (temperature - 20.0))

    def conductor_resistance(self, temperature: float = 20.0) -> float:
        """Ω of one conductor end to end."""
        return self.resistance_per_metre(temperature) * self.length

    def loop_resistance(self, temperature: float = 20.0) -> float:
        """Ω out and back through two conductors (a supply pair's loop)."""
        return 2.0 * self.conductor_resistance(temperature)

    def voltage_drop(self, current: float, temperature: float = 20.0) -> float:
        """V lost round the loop at `current` A: I·2·R(T)."""
        return current * self.loop_resistance(temperature)

    # --- M2.inductance ----------------------------------------------------------------------------------------------

    @property
    def conductor_diameter(self) -> float:
        """m, of the metal."""
        return math.sqrt(4.0 * self.cross_section / math.pi)

    @property
    def insulated_diameter(self) -> float:
        """m, over one conductor's insulation."""
        return self.conductor_diameter + 2.0 * self.insulation_thickness

    @property
    def conductor_spacing(self) -> float:
        """m centre to centre of a pair whose insulations touch (a twisted pair, a zip cord)."""
        return self.insulated_diameter

    def loop_inductance(self, spacing: float | None = None) -> float:
        """H of the loop through two conductors `spacing` m apart (default: touching).

        L = (μ0/π)·length·(1/4 + arccosh(s/(2r))): the external inductance of a two-wire line plus each wire's
        low-frequency internal μ0/(8π) per metre (Paul 2010). A twist leaves the per-metre loop nearly unchanged.
        """
        s = self.conductor_spacing if spacing is None else spacing
        r = self.conductor_diameter / 2.0
        if s <= 2.0 * r:
            raise ValueError(f"{self.name}: spacing {s} m is closer than the conductors' own diameter")
        return MU_0 / math.pi * self.length * (0.25 + math.acosh(s / (2.0 * r)))

    def supply_spike(self, current_slew: float, spacing: float | None = None) -> float:
        """V across the loop while the current changes at `current_slew` A/s: L·di/dt."""
        return self.loop_inductance(spacing) * current_slew

    # --- ampacity -----------------------------------------------------------------------------------------------------

    @property
    def loaded_conductors(self) -> int:
        return self.conductor_count if self.current_carrying_conductors is None else self.current_carrying_conductors

    def bundling_factor(self) -> float:
        """NFPA 70 Table 310.15(C)(1)'s derate for `loaded_conductors` run together (1.0 up to three)."""
        return gauge.bundling_factor(self.loaded_conductors)

    def free_air_ampacity(self) -> float:
        """A: one conductor alone in free air (PowerStream's chassis column, the table Splice uses)."""
        if self.awg not in gauge.CHASSIS_AMPACITY:
            raise ValueError(f"{self.name}: no cited free-air ampacity for awg={self.awg!r}; the table holds "
                             f"{sorted(gauge.CHASSIS_AMPACITY)}. robot_thermal_performance.wire_thermal.ampacity "
                             f"computes one from the physics for any size")
        return gauge.CHASSIS_AMPACITY[self.awg]

    def ampacity(self) -> float:
        """A per conductor, continuous: the free-air rating times the bundling derate.

        WHY no ambient factor here: the cited table states no ambient, so correcting it for one would invent its
        basis. For an ambient (and an insulation rating) of your own use robot_thermal_performance.wire_thermal.
        """
        return self.free_air_ampacity() * self.bundling_factor()

    # --- M2.heat inputs -----------------------------------------------------------------------------------------------

    @property
    def insulation_resistivity(self) -> float:
        """K·m/W: the stated value, else IEC 60287-2-1 Table 1's for the material."""
        if self.insulation_thermal_resistivity is not None:
            return self.insulation_thermal_resistivity
        if self.insulation_material not in gauge.INSULATION_THERMAL_RESISTIVITY:
            raise ValueError(f"{self.name}: no cited thermal resistivity for {self.insulation_material!r}; "
                             f"state insulation_thermal_resistivity= from the wire's datasheet")
        return gauge.INSULATION_THERMAL_RESISTIVITY[self.insulation_material]

    @property
    def heat_capacity_per_metre(self) -> float:
        """J/(K·m) of one conductor's copper (the insulation's left out: the conservative, faster-heating side)."""
        return gauge.COPPER_VOLUMETRIC_HEAT_CAPACITY * self.cross_section

    # --- signal length ------------------------------------------------------------------------------------------------

    def max_length(self, bit_rate: float | None = None) -> float | None:
        """m: the cited link limit for this kind (CAN needs its arbitration `bit_rate` in bit/s); None for power,
        motor-phase and thermistor cables, whose length is limited by drop and heat instead."""
        limit = BY_KIND.get(self.kind)
        return None if limit is None else limit.length_at(bit_rate)

    def length_ok(self, bit_rate: float | None = None) -> bool:
        limit = self.max_length(bit_rate)
        return limit is None or self.length <= limit
