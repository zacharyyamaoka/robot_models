"""The generic cable: a 1 m pair of 18 AWG annealed copper in 0.4 mm PVC rated 80 °C, in free air."""

from __future__ import annotations

from robot_models import references
from robot_models.electrical.cable import gauge
from robot_models.generic.by_type import chosen
from robot_models.generic.default import Default

DEFAULTS = {
    "conductor_cross_section": chosen(gauge.awg_cross_section(18), "18 AWG, a common supply-pair size", 1e-9, 1e-3,
                                      range_basis="chosen", range_why="40 AWG to well past 0000 AWG"),
    "conductor_count": chosen(2, "a pair: go and return", 1, 200, range_basis="physical",
                              range_why="a cable holds at least one conductor"),
    "cable_length": chosen(1.0, "a metre, a short run inside a cell", 1e-3, 1e4, range_basis="physical",
                           range_why="a length is positive"),
    "conductor_resistivity": Default(gauge.COPPER_RESISTIVITY_20C, "typical",
                                     "annealed copper at 20 °C, 58 m/(Ω·mm²)",
                                     reference=references.NBS_HANDBOOK_100),
    "resistance_temperature_coefficient": Default(gauge.COPPER_TEMPERATURE_COEFFICIENT, "typical",
                                                  "annealed copper at 20 °C",
                                                  reference=references.NBS_HANDBOOK_100),
    "conductor_spacing": chosen(1.8e-3, "two 18 AWG conductors in 0.4 mm insulation, touching", 1e-5, 1.0,
                                range_basis="physical", range_why="a spacing is positive"),
    "insulation_thickness": chosen(0.4e-3, "a common hookup-wire wall", 1e-5, 1e-2, range_basis="physical",
                                   range_why="a thickness is positive"),
    "insulation_thermal_resistivity": Default(gauge.INSULATION_THERMAL_RESISTIVITY["pvc"], "typical",
                                              "PVC insulation, IEC 60287-2-1 Table 1",
                                              reference=references.IEC_60287_2_1),
    "insulation_temperature_rating": chosen(80.0, "a common PVC hookup-wire rating; read your wire's own", -50.0,
                                            400.0),
    "conductor_volumetric_heat_capacity": Default(gauge.COPPER_VOLUMETRIC_HEAT_CAPACITY, "typical",
                                                  "copper: 8890 kg/m³ × 385 J/(kg·K)",
                                                  reference=references.BERGMAN_2011),
    "surface_emissivity": chosen(0.9, "a dull PVC or rubber jacket", 0.0, 1.0, range_basis="physical",
                                 range_why="an emissivity lies in [0, 1]"),
}
