"""Wire gauges, conductor and insulation materials, and the bundling derate: the cited numbers a Cable runs on.

    from robot_models.electrical.cable.gauge import awg_cross_section, CHASSIS_AMPACITY
    awg_cross_section(18)      # 8.23e-07 m², from the AWG's defining diameters
    CHASSIS_AMPACITY[18]       # 16.0 A: one conductor in free air, the table Splice's wire checks use

Every value carries its source beside it. SI units throughout.
"""

from __future__ import annotations

import math

# --- the American Wire Gage -------------------------------------------------------------------------------------------
# NBS Handbook 100 (1966) §2.2: gauge 36 is 0.0050 in and gauge 0000 is 0.4600 in, with 38 geometric steps between,
# so d(n) = 0.0050 in · 92^((36 − n)/39) = 127 µm · 92^((36 − n)/39).
AWG_36_DIAMETER = 0.127e-3  # m (0.0050 in)
AWG_STEP_BASE = 92.0
AWG_STEPS = 39.0


def awg_diameter(awg: int) -> float:
    """Diameter in m of a solid conductor of American Wire Gage `awg` (0 for 1/0; -1 for 2/0, -2, -3 for 4/0)."""
    return AWG_36_DIAMETER * AWG_STEP_BASE ** ((36 - awg) / AWG_STEPS)


def awg_cross_section(awg: int) -> float:
    """Cross-section in m² of American Wire Gage `awg`: π·d²/4."""
    return math.pi * awg_diameter(awg) ** 2 / 4.0


# --- conductor metal --------------------------------------------------------------------------------------------------
# Annealed copper, NBS Handbook 100 (1966), the international standard's three defining values at 20 °C:
# conductivity 58 m/(Ω·mm²), density 8.89 g/cm³, temperature coefficient 0.00393 /K.
COPPER_RESISTIVITY_20C = 1.0 / 58.0e6  # Ω·m (1.7241e-8)
COPPER_TEMPERATURE_COEFFICIENT = 0.00393  # 1/K at 20 °C
COPPER_DENSITY = 8890.0  # kg/m³
# Bergman, Lavine, Incropera, DeWitt (2011), Fundamentals of Heat and Mass Transfer 7th ed., Table A.1: pure copper
# at 300 K, c_p = 385 J/(kg·K).
COPPER_SPECIFIC_HEAT = 385.0  # J/(kg·K)
COPPER_VOLUMETRIC_HEAT_CAPACITY = COPPER_DENSITY * COPPER_SPECIFIC_HEAT  # J/(m³·K)

# --- insulation ------------------------------------------------------------------------------------------------------
# IEC 60287-2-1 Table 1, thermal resistivity of insulating materials (K·m/W): PVC 5.0 (cables up to 3 kV),
# polyethylene 3.5, XLPE 3.5. A material it does not list (PTFE, silicone) has no value here: state your wire's own.
INSULATION_THERMAL_RESISTIVITY = {
    "pvc": 5.0,
    "pe": 3.5,
    "xlpe": 3.5,
}

# --- one conductor's ampacity in free air -----------------------------------------------------------------------------
# PowerStream's wire-gauge table, "Maximum amps for chassis wiring" column: one conductor in free air, not bundled,
# "a conservative rating" (https://www.powerstream.com/Wire_Size.htm). The page states no ambient or insulation
# temperature for it, so no ambient correction is applied to these numbers: the ambient derate is physics, in
# robot_thermal_performance.wire_thermal. ONE TRUTH: the same rows Splice's library.ts WIRE_ROWS hold (awg, mm², Ω/km,
# A); tests/test_cable.py pins them against that file whenever the sibling checkout is present.
POWERSTREAM_URL = "https://www.powerstream.com/Wire_Size.htm"
POWERSTREAM_ROWS = (  # (awg, area mm², Ω/km of copper at 20 °C, chassis A)
    (10, 5.26, 3.276, 55.0),
    (12, 3.31, 5.209, 41.0),
    (14, 2.08, 8.282, 32.0),
    (16, 1.31, 13.17, 22.0),
    (18, 0.823, 20.94, 16.0),
    (20, 0.519, 33.29, 11.0),
    (22, 0.327, 52.94, 7.0),
    (24, 0.205, 84.2, 3.5),
    (26, 0.128, 133.9, 2.2),
    (28, 0.08, 212.9, 1.4),
)
CHASSIS_AMPACITY = {row[0]: row[3] for row in POWERSTREAM_ROWS}  # A by AWG

# --- bundling --------------------------------------------------------------------------------------------------------
# NFPA 70 (NEC 2023) Table 310.15(C)(1): ampacity adjustment for more than three current-carrying conductors
# together. (fewest conductors in the row, factor); up to 3 conductors: 1.0.
BUNDLING_FACTORS = (
    (4, 0.80),
    (7, 0.70),
    (10, 0.50),
    (21, 0.45),
    (31, 0.40),
    (41, 0.35),
)


def bundling_factor(current_carrying_conductors: int) -> float:
    """NFPA 70 Table 310.15(C)(1)'s factor for this many current-carrying conductors run together (1.0 up to 3)."""
    if current_carrying_conductors < 1:
        raise ValueError(f"current_carrying_conductors must be at least 1, got {current_carrying_conductors}")
    factor = 1.0
    for fewest, row_factor in BUNDLING_FACTORS:
        if current_carrying_conductors >= fewest:
            factor = row_factor
    return factor
