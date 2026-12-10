"""The ladder of a cable: one or more insulated conductors, as power, motor phases or a signal pair.

    from robot_models.electrical.cable.ladder import LADDER
    LADDER.parameters("M2.heat")   # what the conductor-heating model needs, M1's names included

Models: M0 an ideal conductor, M1 its resistance and how it rises with temperature (the voltage drop at a current),
M2.inductance a pair's loop inductance (the L·di/dt spike on a long supply run), M2.heat the conductor's temperature
under I²R heating against its insulation and the free air around it. How the cable is routed (its ambient, how many
current-carrying conductors run beside it) is not a model's parameter: see `deployment`.

The numbers (the gauge table, the cited limits) and the code that runs these models are `cable.py`, `gauge.py` and
`signal_limits.py` beside this file; robot_thermal_performance's `wire_thermal` integrates M2.heat over a current
profile. Spec: PEP 0004 (one ladder per part type).
"""

from robot_models import references
from robot_models.ladder import Alias, DeploymentOnly, Ladder, Parameter, Rung

# --- the vocabulary, grouped by the rung that first reads each name ---------------------------------------------------

# M1.resistance: the conductor's DC resistance and its temperature rise.
CONDUCTOR_CROSS_SECTION = Parameter(
    name="conductor_cross_section",
    unit="m²",
    shape="scalar",
    definition="Cross-sectional area of one conductor's metal.",
)
CONDUCTOR_COUNT = Parameter(
    name="conductor_count",
    unit="",
    shape="integer",
    definition="How many insulated conductors the cable holds: 2 for a pair, 3 for motor phases.",
)
CABLE_LENGTH = Parameter(
    name="cable_length",
    unit="m",
    shape="scalar",
    definition="The cable's length end to end; a loop through a pair runs twice it.",
)
CONDUCTOR_RESISTIVITY = Parameter(
    name="conductor_resistivity",
    unit="Ω·m",
    shape="scalar",
    definition="The conductor metal's electrical resistivity at 20 °C.",
)
RESISTANCE_TEMPERATURE_COEFFICIENT = Parameter(
    name="resistance_temperature_coefficient",
    unit="1/K",
    shape="scalar",
    definition="The fractional rise of the conductor's resistance per kelvin above 20 °C.",
)

# M2.inductance: the loop a pair encloses.
CONDUCTOR_SPACING = Parameter(
    name="conductor_spacing",
    unit="m",
    shape="scalar",
    definition="Centre-to-centre distance between a pair's go and return conductors.",
)

# M2.heat: the conductor's heat, its insulation and the air around it.
INSULATION_THICKNESS = Parameter(
    name="insulation_thickness",
    unit="m",
    shape="scalar",
    definition="Radial thickness of the insulation around one conductor.",
)
INSULATION_THERMAL_RESISTIVITY = Parameter(
    name="insulation_thermal_resistivity",
    unit="K·m/W",
    shape="scalar",
    definition="The insulation material's thermal resistivity (one over its thermal conductivity).",
)
INSULATION_TEMPERATURE_RATING = Parameter(
    name="insulation_temperature_rating",
    unit="°C",
    shape="scalar",
    definition="The highest conductor temperature the insulation is rated for continuously.",
)
CONDUCTOR_VOLUMETRIC_HEAT_CAPACITY = Parameter(
    name="conductor_volumetric_heat_capacity",
    unit="J/(m³·K)",
    shape="scalar",
    definition="Heat the conductor metal stores per cubic metre per kelvin: its density times its specific heat.",
)
SURFACE_EMISSIVITY = Parameter(
    name="surface_emissivity",
    unit="",
    shape="scalar",
    definition="The insulation surface's infrared emissivity, for its radiation to the surroundings.",
)

VOCABULARY = (
    CONDUCTOR_CROSS_SECTION,
    CONDUCTOR_COUNT,
    CABLE_LENGTH,
    CONDUCTOR_RESISTIVITY,
    RESISTANCE_TEMPERATURE_COEFFICIENT,
    CONDUCTOR_SPACING,
    INSULATION_THICKNESS,
    INSULATION_THERMAL_RESISTIVITY,
    INSULATION_TEMPERATURE_RATING,
    CONDUCTOR_VOLUMETRIC_HEAT_CAPACITY,
    SURFACE_EMISSIVITY,
)

# --- the rungs, M0 upward ---------------------------------------------------------------------------------------------

RUNGS = (
    Rung(
        level=0,
        name="ideal",
        title="An ideal conductor: no drop, no inductance, no heat",
        base=None,
        equation="V_drop = 0; L = 0",
        references=(references.NBS_HANDBOOK_100,),
    ),
    Rung(
        level=1,
        name="resistance",
        title="DC resistance that rises with conductor temperature",
        base="M0.ideal",
        adds=("conductor_cross_section", "conductor_count", "cable_length", "conductor_resistivity",
              "resistance_temperature_coefficient"),
        equation="R(T) = conductor_resistivity·cable_length/conductor_cross_section·(1 + "
                 "resistance_temperature_coefficient·(T − 20 °C)) per conductor; V_drop = I·2·R(T) round a pair",
        references=(references.NBS_HANDBOOK_100,),
    ),
    Rung(
        level=2,
        name="inductance",
        title="A pair's loop inductance: the supply spike on a long run",
        base="M1.resistance",
        adds=("conductor_spacing",),
        equation="L = (μ0/π)·cable_length·(1/4 + arccosh(conductor_spacing/(2·r))), r = √(conductor_cross_section/π); "
                 "V_spike = L·di/dt",
        references=(references.PAUL_2010,),
    ),
    Rung(
        level=2,
        name="heat",
        title="Conductor heating against its insulation and the free air",
        base="M1.resistance",
        adds=("insulation_thickness", "insulation_thermal_resistivity", "insulation_temperature_rating",
              "conductor_volumetric_heat_capacity", "surface_emissivity"),
        equation="C'·dT/dt = I²·R'(T) − (T − T_a)/(R'_ins + 1/(π·D·(h_c + h_r))) per metre; "
                 "C' = conductor_volumetric_heat_capacity·conductor_cross_section, "
                 "R'_ins = insulation_thermal_resistivity·ln(D/d)/(2π), h_c Churchill–Chu natural convection, "
                 "h_r = surface_emissivity·σ·(T_s + T_a)(T_s² + T_a²); fails when T reaches "
                 "insulation_temperature_rating",
        references=(references.CHURCHILL_CHU_1975, references.BERGMAN_2011, references.IEC_60287_2_1,
                    references.NFPA_70_2023),
        # WHY the conductor's heat capacity alone: leaving the insulation's out makes the time constant shorter, so
        # a burst heats the model faster than the real wire (the conservative side for a pass/fail).
    ),
)

# --- other names and what a deployment sets ---------------------------------------------------------------------------

ALIASES = (
    Alias(
        name="awg",
        canonical="conductor_cross_section",
        note="American Wire Gage number: d = 127 µm·92^((36 − n)/39), area π·d²/4 (NBS Handbook 100 §2.2).",
        unit="AWG",
    ),
    Alias(name="length_m", canonical="cable_length"),
    Alias(name="area_mm2", canonical="conductor_cross_section", unit="mm²"),
)

DEPLOYMENT = (
    DeploymentOnly(
        name="ambient_temperature",
        role="assembly",
        why="The air around the cable where it is routed: the installation's, never the cable type's.",
    ),
    DeploymentOnly(
        name="current_carrying_conductors",
        role="assembly",
        why="How many loaded conductors run bundled together where the cable is routed: it sets the bundling "
            "derate (NFPA 70 Table 310.15(C)(1)).",
    ),
    DeploymentOnly(
        name="signal_bit_rate",
        role="config",
        why="A bus's configured bit rate (a CAN bus's arbitration rate): it sets the bus's length limit.",
    ),
)

LADDER = Ladder(
    type="cable",
    title="A cable: one or more insulated conductors carrying power, motor phases or a signal.",
    vocabulary=VOCABULARY,
    rungs=RUNGS,
    aliases=ALIASES,
    deployment=DEPLOYMENT,
)
