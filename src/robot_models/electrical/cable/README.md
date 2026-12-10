> **Generated file.** Written by [`tools/make_type_docs.py`](../../../../tools/make_type_docs.py) from this folder's [`ladder.py`](ladder.py): edit the ladder, not this file, then run `python tools/make_type_docs.py` from the repository root.

# cable

A cable: one or more insulated conductors carrying power, motor phases or a signal.

**4 models** on 3 rungs · 11 parameters across its models · 3 aliases · 0 packed names · 3 deployment-only names · folder `electrical/cable/`.

In code: `ladders()["cable"]` from [`robot_models.ladder`](../../ladder.py). Every type: [docs/TYPES.md](../../../../docs/TYPES.md). Spec: [PEP 0004](../../../../docs/peps/0004-model-ladders-by-type.md).

## About

From the docstring of [`ladder.py`](ladder.py):

    from robot_models.electrical.cable.ladder import LADDER
    LADDER.parameters("M2.heat")   # what the conductor-heating model needs, M1's names included

Models: M0 an ideal conductor, M1 its resistance and how it rises with temperature (the voltage drop at a current),
M2.inductance a pair's loop inductance (the L·di/dt spike on a long supply run), M2.heat the conductor's temperature
under I²R heating against its insulation and the free air around it. How the cable is routed (its ambient, how many
current-carrying conductors run beside it) is not a model's parameter: see `deployment`.

The numbers (the gauge table, the cited limits) and the code that runs these models are `cable.py`, `gauge.py` and
`signal_limits.py` beside this file; robot_thermal_performance's `wire_thermal` integrates M2.heat over a current
profile. Spec: PEP 0004 (one ladder per part type).

## The ladder

```mermaid
flowchart BT
  M0_ideal["M0.ideal<br/>An ideal conductor: no<br/>drop, no inductance, no<br/>heat"]
  M1_resistance["M1.resistance<br/>DC resistance that rises<br/>with conductor<br/>temperature"]
  M2_inductance["M2.inductance<br/>A pair's loop<br/>inductance: the supply<br/>spike on a long run"]
  M2_heat["M2.heat<br/>Conductor heating<br/>against its insulation<br/>and the free air"]
  M0_ideal --> M1_resistance
  M1_resistance --> M2_inductance
  M1_resistance --> M2_heat
  classDef physics fill:#e8f1fb,stroke:#2f6aa3,color:#10243a
  class M0_ideal,M1_resistance,M2_inductance,M2_heat physics
```

Read it bottom up: each solid arrow runs from a model's base to the model that extends it, and a model needs everything below it on its own chain (its fallback). Models on the same rung (the same M number) are variants of each other. Blue box: a physics model.

## Models

Bottom up, one row per model; models on the same rung are variants of each other. *Parameters* is how many named parameters the model reads, everything its base reads included. *Needs* is what the model cannot run without, new over its base; *reads when stated* is what it uses when a source states it. A model needs everything its base needs.

| model | title | parameters | base | needs (adds) | reads when stated (optional) | code | equation | references |
| --- | --- | ---: | --- | --- | --- | --- | --- | --- |
| <a id="rung-m0-ideal"></a>`M0.ideal` | An ideal conductor: no drop, no inductance, no heat | 0 | — | — | — | — | `V_drop = 0; L = 0` | [NBS_HANDBOOK_100](#ref-nbs_handbook_100) |
| <a id="rung-m1-resistance"></a>`M1.resistance` | DC resistance that rises with conductor temperature | 5 | [`M0.ideal`](#rung-m0-ideal) | `conductor_cross_section`, `conductor_count`, `cable_length`, `conductor_resistivity`, `resistance_temperature_coefficient` | — | — | `R(T) = conductor_resistivity·cable_length/conductor_cross_section·(1 + resistance_temperature_coefficient·(T − 20 °C)) per conductor; V_drop = I·2·R(T) round a pair` | [NBS_HANDBOOK_100](#ref-nbs_handbook_100) |
| <a id="rung-m2-inductance"></a>`M2.inductance` | A pair's loop inductance: the supply spike on a long run | 6 | [`M1.resistance`](#rung-m1-resistance) | `conductor_spacing` | — | — | `L = (μ0/π)·cable_length·(1/4 + arccosh(conductor_spacing/(2·r))), r = √(conductor_cross_section/π); V_spike = L·di/dt` | [PAUL_2010](#ref-paul_2010) |
| <a id="rung-m2-heat"></a>`M2.heat` | Conductor heating against its insulation and the free air | 10 | [`M1.resistance`](#rung-m1-resistance) | `insulation_thickness`, `insulation_thermal_resistivity`, `insulation_temperature_rating`, `conductor_volumetric_heat_capacity`, `surface_emissivity` | — | — | `C'·dT/dt = I²·R'(T) − (T − T_a)/(R'_ins + 1/(π·D·(h_c + h_r))) per metre; C' = conductor_volumetric_heat_capacity·conductor_cross_section, R'_ins = insulation_thermal_resistivity·ln(D/d)/(2π), h_c Churchill–Chu natural convection, h_r = surface_emissivity·σ·(T_s + T_a)(T_s² + T_a²); fails when T reaches insulation_temperature_rating` | [CHURCHILL_CHU_1975](#ref-churchill_chu_1975), [BERGMAN_2011](#ref-bergman_2011), [IEC_60287_2_1](#ref-iec_60287_2_1), [NFPA_70_2023](#ref-nfpa_70_2023) |

## Vocabulary

Every parameter the ladder holds, by the model that first reads it. — as a unit: dimensionless (a ratio or a count).

| parameter | SI unit | shape | definition | first read on |
| --- | --- | --- | --- | --- |
| <a id="param-conductor_cross_section"></a>`conductor_cross_section` | m² | scalar | Cross-sectional area of one conductor's metal. | [`M1.resistance`](#rung-m1-resistance) |
| <a id="param-conductor_count"></a>`conductor_count` | — | integer | How many insulated conductors the cable holds: 2 for a pair, 3 for motor phases. | [`M1.resistance`](#rung-m1-resistance) |
| <a id="param-cable_length"></a>`cable_length` | m | scalar | The cable's length end to end; a loop through a pair runs twice it. | [`M1.resistance`](#rung-m1-resistance) |
| <a id="param-conductor_resistivity"></a>`conductor_resistivity` | Ω·m | scalar | The conductor metal's electrical resistivity at 20 °C. | [`M1.resistance`](#rung-m1-resistance) |
| <a id="param-resistance_temperature_coefficient"></a>`resistance_temperature_coefficient` | 1/K | scalar | The fractional rise of the conductor's resistance per kelvin above 20 °C. | [`M1.resistance`](#rung-m1-resistance) |
| <a id="param-conductor_spacing"></a>`conductor_spacing` | m | scalar | Centre-to-centre distance between a pair's go and return conductors. | [`M2.inductance`](#rung-m2-inductance) |
| <a id="param-insulation_thickness"></a>`insulation_thickness` | m | scalar | Radial thickness of the insulation around one conductor. | [`M2.heat`](#rung-m2-heat) |
| <a id="param-insulation_thermal_resistivity"></a>`insulation_thermal_resistivity` | K·m/W | scalar | The insulation material's thermal resistivity (one over its thermal conductivity). | [`M2.heat`](#rung-m2-heat) |
| <a id="param-insulation_temperature_rating"></a>`insulation_temperature_rating` | °C | scalar | The highest conductor temperature the insulation is rated for continuously. | [`M2.heat`](#rung-m2-heat) |
| <a id="param-conductor_volumetric_heat_capacity"></a>`conductor_volumetric_heat_capacity` | J/(m³·K) | scalar | Heat the conductor metal stores per cubic metre per kelvin: its density times its specific heat. | [`M2.heat`](#rung-m2-heat) |
| <a id="param-surface_emissivity"></a>`surface_emissivity` | — | scalar | The insulation surface's infrared emissivity, for its radiation to the surroundings. | [`M2.heat`](#rung-m2-heat) |

## Aliases

Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

| alias | canonical | unit | note |
| --- | --- | --- | --- |
| `area_mm2` | [`conductor_cross_section`](#param-conductor_cross_section) | mm² |   |
| `awg` | [`conductor_cross_section`](#param-conductor_cross_section) | AWG | American Wire Gage number: d = 127 µm·92^((36 − n)/39), area π·d²/4 (NBS Handbook 100 §2.2). |
| `length_m` | [`cable_length`](#param-cable_length) | m *(canonical)* |   |

## Packed names

Names for one array that carries several of these parameters; never read as one parameter.

None.

## Deployment-only names

Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

- *assembly*: a property of where the part is mounted (the station's gravity, a base frame): the description's.
- *config*: a setting a deployment writes (a gain, a cap, a rate): read from its config, never fitted to the type.

| name | role | where it belongs |
| --- | --- | --- |
| `ambient_temperature` | assembly | The air around the cable where it is routed: the installation's, never the cable type's. |
| `current_carrying_conductors` | assembly | How many loaded conductors run bundled together where the cable is routed: it sets the bundling derate (NFPA 70 Table 310.15(C)(1)). |
| `signal_bit_rate` | config | A bus's configured bit rate (a CAN bus's arbitration rate): it sets the bus's length limit. |

## References

The works the models cite, by their names in [`robot_models.references`](../../references.py).

- <a id="ref-bergman_2011"></a>**BERGMAN_2011**: Bergman, Lavine, Incropera, DeWitt (2011). Fundamentals of Heat and Mass Transfer, 7th ed. Wiley. no stable URL or DOI (book). What the model uses: Table A.1 (copper's specific heat), Table A.4 (air at atmospheric pressure), radiation exchange. Cited by [`M2.heat`](#rung-m2-heat).
- <a id="ref-churchill_chu_1975"></a>**CHURCHILL_CHU_1975**: Churchill, Chu (1975). Correlating equations for laminar and turbulent free convection from a horizontal cylinder. International Journal of Heat and Mass Transfer 18(9):1049-1053. [doi:10.1016/0017-9310(75)90222-7](https://doi.org/10.1016/0017-9310%2875%2990222-7). What the model uses: the natural-convection Nusselt number of a horizontal cylinder, any Rayleigh number. Cited by [`M2.heat`](#rung-m2-heat).
- <a id="ref-iec_60287_2_1"></a>**IEC_60287_2_1**: IEC 60287-2-1 (2015). Electric cables - Calculation of the current rating - Part 2-1: Thermal resistance. no stable URL or DOI (standard). What the model uses: Table 1: the thermal resistivity of insulation materials (PVC, PE, XLPE). Cited by [`M2.heat`](#rung-m2-heat).
- <a id="ref-nbs_handbook_100"></a>**NBS_HANDBOOK_100**: National Bureau of Standards (1966). Copper Wire Tables. NBS Handbook 100. [https://nvlpubs.nist.gov/nistpubs/Legacy/hb/nbshandbook100.pdf](https://nvlpubs.nist.gov/nistpubs/Legacy/hb/nbshandbook100.pdf) (standard). What the model uses: annealed copper at 20 °C: conductivity 58 m/(Ω·mm²), density 8.89 g/cm³, temperature coefficient 0.00393 /K; the American Wire Gage's diameters (§2.2). Cited by [`M0.ideal`](#rung-m0-ideal), [`M1.resistance`](#rung-m1-resistance).
- <a id="ref-nfpa_70_2023"></a>**NFPA_70_2023**: NFPA 70 (2023). National Electrical Code. National Fire Protection Association. [https://www.nfpa.org/codes-and-standards/nfpa-70-standard-development/70](https://www.nfpa.org/codes-and-standards/nfpa-70-standard-development/70) (standard). What the model uses: Table 310.15(C)(1): ampacity adjustment for more than three current-carrying conductors together. Cited by [`M2.heat`](#rung-m2-heat).
- <a id="ref-paul_2010"></a>**PAUL_2010**: Paul (2010). Inductance: Loop and Partial. Wiley-IEEE Press. [doi:10.1002/9780470561232](https://doi.org/10.1002/9780470561232) (book). What the model uses: the loop inductance of a two-wire line, internal inductance included. Cited by [`M2.inductance`](#rung-m2-inductance).
