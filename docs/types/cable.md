> **Generated page.** Written by [`tools/make_type_docs.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/tools/make_type_docs.py) from this type's [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/electrical/cable/ladder.py), its contract and its generic defaults: edit that, not this page, then run `python tools/make_type_docs.py --site` from the repository root.

# cable

A cable: one or more insulated conductors carrying power, motor phases or a signal.

**4 rungs** · 11 parameters · 3 aliases · 0 packed names · 3 deployment-only names · folder `electrical/cable/`.

In code: `ladders()["cable"]` from [`robot_models.ladder`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/ladder.py). Every type: [all types](../index.md). Spec: [PEP 0004](../peps/0004-model-ladders-by-type.md).

Three views of one type. **Outside**: the contract a driver of it implements. **Inside**: its model ladder, from the ideal model up. **Generic**: a parametric part with a default and a range for every parameter.

=== "Outside"

    **No outside**: a passive or internal part, so it has an inside and a generic part only. The part types with an outside (a contract a driver implements, `robot_models.interfaces`): [`camera`](camera.md), [`conveyor`](conveyor.md), [`depth_camera`](depth_camera.md), [`encoder`](encoder.md), [`gripper`](gripper.md), [`hyperspectral_camera`](hyperspectral_camera.md), [`integrated_servo`](integrated_servo.md).


=== "Inside"

    ### About

    From the docstring of [`ladder.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/electrical/cable/ladder.py):

        from robot_models.electrical.cable.ladder import LADDER
        LADDER.parameters("M2.heat")   # what the conductor-heating rung needs, M1's names included

    Rungs: M0 an ideal conductor, M1 its resistance and how it rises with temperature (the voltage drop at a current),
    M2.inductance a pair's loop inductance (the L·di/dt spike on a long supply run), M2.heat the conductor's temperature
    under I²R heating against its insulation and the free air around it. How the cable is routed (its ambient, how many
    current-carrying conductors run beside it) is not on a rung: see `deployment`.

    The numbers (the gauge table, the cited limits) and the code that runs these rungs are `cable.py`, `gauge.py` and
    `signal_limits.py` beside this file; robot_thermal_performance's `wire_thermal` integrates M2.heat over a current
    profile. Spec: PEP 0004 (one ladder per part type).

    ### The ladder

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

    Read it bottom up: each solid arrow runs from a rung's base to the rung that extends it, and a rung needs everything below it on its own chain (its fallback). Blue box: a physics rung.

    ### Rungs

    Bottom up. *Needs* is what the rung's model cannot run without, new over its base; *reads when stated* is what it uses when a source states it. A rung needs everything its base needs.

    *Runs code*: whether robot_models has code that runs this rung's equation today, and where. "no" means the rung is a model as data (its names, equation and references) that a twin or a fit implements elsewhere.

    | rung | title | base | needs (adds) | reads when stated (optional) | code | equation | references | runs code |
    | --- | --- | --- | --- | --- | --- | --- | --- | --- |
    | <a id="rung-m0-ideal"></a>`M0.ideal` | An ideal conductor: no drop, no inductance, no heat | — | — | — | — | `V_drop = 0; L = 0` | [NBS_HANDBOOK_100](#ref-nbs_handbook_100) | no |
    | <a id="rung-m1-resistance"></a>`M1.resistance` | DC resistance that rises with conductor temperature | [`M0.ideal`](#rung-m0-ideal) | `conductor_cross_section`, `conductor_count`, `cable_length`, `conductor_resistivity`, `resistance_temperature_coefficient` | — | — | `R(T) = conductor_resistivity·cable_length/conductor_cross_section·(1 + resistance_temperature_coefficient·(T − 20 °C)) per conductor; V_drop = I·2·R(T) round a pair` | [NBS_HANDBOOK_100](#ref-nbs_handbook_100) | **yes**: [`electrical/cable/cable.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/electrical/cable/cable.py), `Cable.voltage_drop`, `Cable.ampacity` |
    | <a id="rung-m2-inductance"></a>`M2.inductance` | A pair's loop inductance: the supply spike on a long run | [`M1.resistance`](#rung-m1-resistance) | `conductor_spacing` | — | — | `L = (μ0/π)·cable_length·(1/4 + arccosh(conductor_spacing/(2·r))), r = √(conductor_cross_section/π); V_spike = L·di/dt` | [PAUL_2010](#ref-paul_2010) | **yes**: [`electrical/cable/cable.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/electrical/cable/cable.py), `Cable.loop_inductance` |
    | <a id="rung-m2-heat"></a>`M2.heat` | Conductor heating against its insulation and the free air | [`M1.resistance`](#rung-m1-resistance) | `insulation_thickness`, `insulation_thermal_resistivity`, `insulation_temperature_rating`, `conductor_volumetric_heat_capacity`, `surface_emissivity` | — | — | `C'·dT/dt = I²·R'(T) − (T − T_a)/(R'_ins + 1/(π·D·(h_c + h_r))) per metre; C' = conductor_volumetric_heat_capacity·conductor_cross_section, R'_ins = insulation_thermal_resistivity·ln(D/d)/(2π), h_c Churchill–Chu natural convection, h_r = surface_emissivity·σ·(T_s + T_a)(T_s² + T_a²); fails when T reaches insulation_temperature_rating` | [CHURCHILL_CHU_1975](#ref-churchill_chu_1975), [BERGMAN_2011](#ref-bergman_2011), [IEC_60287_2_1](#ref-iec_60287_2_1), [NFPA_70_2023](#ref-nfpa_70_2023) | **partly**: [`electrical/cable/cable.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/electrical/cable/cable.py), the inputs; the heating runs in robot_thermal_performance.wire_thermal |

    ### Vocabulary

    Every parameter the ladder holds, by the rung that first reads it. — as a unit: dimensionless (a ratio or a count).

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

    ### Aliases

    Other names a source uses for one of these parameters. A note says how it differs when it is not the same quantity one for one. The unit is the one the source writes its values in; *(canonical)* after it marks an alias stored with no unit of its own, which robot_models reads as the canonical parameter's SI unit, shown here spelled out. A note can still qualify that unit.

    | alias | canonical | unit | note |
    | --- | --- | --- | --- |
    | `area_mm2` | [`conductor_cross_section`](#param-conductor_cross_section) | mm² |   |
    | `awg` | [`conductor_cross_section`](#param-conductor_cross_section) | AWG | American Wire Gage number: d = 127 µm·92^((36 − n)/39), area π·d²/4 (NBS Handbook 100 §2.2). |
    | `length_m` | [`cable_length`](#param-cable_length) | m *(canonical)* |   |

    ### Packed names

    Names for one array that carries several of these parameters; never read as one parameter.

    None.

    ### Deployment-only names

    Names some model reads that are not the type's own: a deployment sets them, or the mount gives them.

    - *assembly*: a property of where the part is mounted (the station's gravity, a base frame): the description's.
    - *config*: a setting a deployment writes (a gain, a cap, a rate): read from its config, never fitted to the type.

    | name | role | where it belongs |
    | --- | --- | --- |
    | `ambient_temperature` | assembly | The air around the cable where it is routed: the installation's, never the cable type's. |
    | `current_carrying_conductors` | assembly | How many loaded conductors run bundled together where the cable is routed: it sets the bundling derate (NFPA 70 Table 310.15(C)(1)). |
    | `signal_bit_rate` | config | A bus's configured bit rate (a CAN bus's arbitration rate): it sets the bus's length limit. |

    ### References

    The works the rungs cite, by their names in [`robot_models.references`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/references.py).

    - <a id="ref-bergman_2011"></a>**BERGMAN_2011**: Bergman, Lavine, Incropera, DeWitt (2011). Fundamentals of Heat and Mass Transfer, 7th ed. Wiley. no stable URL or DOI (book). What the rung uses: Table A.1 (copper's specific heat), Table A.4 (air at atmospheric pressure), radiation exchange. Cited by [`M2.heat`](#rung-m2-heat).
    - <a id="ref-churchill_chu_1975"></a>**CHURCHILL_CHU_1975**: Churchill, Chu (1975). Correlating equations for laminar and turbulent free convection from a horizontal cylinder. International Journal of Heat and Mass Transfer 18(9):1049-1053. [doi:10.1016/0017-9310(75)90222-7](https://doi.org/10.1016/0017-9310%2875%2990222-7). What the rung uses: the natural-convection Nusselt number of a horizontal cylinder, any Rayleigh number. Cited by [`M2.heat`](#rung-m2-heat).
    - <a id="ref-iec_60287_2_1"></a>**IEC_60287_2_1**: IEC 60287-2-1 (2015). Electric cables - Calculation of the current rating - Part 2-1: Thermal resistance. no stable URL or DOI (standard). What the rung uses: Table 1: the thermal resistivity of insulation materials (PVC, PE, XLPE). Cited by [`M2.heat`](#rung-m2-heat).
    - <a id="ref-nbs_handbook_100"></a>**NBS_HANDBOOK_100**: National Bureau of Standards (1966). Copper Wire Tables. NBS Handbook 100. [https://nvlpubs.nist.gov/nistpubs/Legacy/hb/nbshandbook100.pdf](https://nvlpubs.nist.gov/nistpubs/Legacy/hb/nbshandbook100.pdf) (standard). What the rung uses: annealed copper at 20 °C: conductivity 58 m/(Ω·mm²), density 8.89 g/cm³, temperature coefficient 0.00393 /K; the American Wire Gage's diameters (§2.2). Cited by [`M0.ideal`](#rung-m0-ideal), [`M1.resistance`](#rung-m1-resistance).
    - <a id="ref-nfpa_70_2023"></a>**NFPA_70_2023**: NFPA 70 (2023). National Electrical Code. National Fire Protection Association. [https://www.nfpa.org/codes-and-standards/nfpa-70-standard-development/70](https://www.nfpa.org/codes-and-standards/nfpa-70-standard-development/70) (standard). What the rung uses: Table 310.15(C)(1): ampacity adjustment for more than three current-carrying conductors together. Cited by [`M2.heat`](#rung-m2-heat).
    - <a id="ref-paul_2010"></a>**PAUL_2010**: Paul (2010). Inductance: Loop and Partial. Wiley-IEEE Press. [doi:10.1002/9780470561232](https://doi.org/10.1002/9780470561232) (book). What the rung uses: the loop inductance of a two-wire line, internal inductance included. Cited by [`M2.inductance`](#rung-m2-inductance).

=== "Generic"

    The generic part: a `cable` with a default for every parameter, and a reasonable range for most, each with its basis. Read from `robot_models.generic.defaults('cable')` (source: [`generic/by_type/cable.py`](https://github.com/zacharyyamaoka/robot_models/blob/main/src/robot_models/generic/by_type/cable.py)). Spec: [PEP 0006](../peps/0006-generic-parts.md).

    Bases:

    - **physical**: a bound physics sets (an efficiency is at most 1, a ratio is positive)
    - **typical**: a typical value or range a cited work reports
    - **chosen**: chosen as a reasonable middle for a prototype; set it to what you want

    ### Example

    ```python
    from robot_models.generic import generic

    part = generic("cable", conductor_cross_section=1.65e-06)
    print(part)

    print(part.conductor_cross_section)
    print(part.source("conductor_cross_section"))

    print(part.source("conductor_count"))
    ```

    Prints:

    ```text
    GenericPart(cable: 11 values, set by you: conductor_cross_section=1.65e-06)
    1.65e-06
    generic cable: set by the caller
    generic cable: default (chosen: a pair: go and return)
    ```

    ### Defaults and ranges

    Values in the parameter's SI unit. A value outside its range raises `OutsideRange` unless `allow_outside=True`.

    | parameter | SI unit | default | basis: why | range | range basis: why | reference |
    | --- | --- | --- | --- | --- | --- | --- |
    | [`conductor_cross_section`](#param-conductor_cross_section) | m² | `8.230468337313144e-07` | chosen: 18 AWG, a common supply-pair size | `[1e-09, 0.001]` | chosen: 40 AWG to well past 0000 AWG | — |
    | [`conductor_count`](#param-conductor_count) | — | `2` | chosen: a pair: go and return | `[1, 200]` | physical: a cable holds at least one conductor | — |
    | [`cable_length`](#param-cable_length) | m | `1.0` | chosen: a metre, a short run inside a cell | `[0.001, 10000.0]` | physical: a length is positive | — |
    | [`conductor_resistivity`](#param-conductor_resistivity) | Ω·m | `1.724137931034483e-08` | typical: annealed copper at 20 °C, 58 m/(Ω·mm²) | — | — | NBS_HANDBOOK_100 |
    | [`resistance_temperature_coefficient`](#param-resistance_temperature_coefficient) | 1/K | `0.00393` | typical: annealed copper at 20 °C | — | — | NBS_HANDBOOK_100 |
    | [`conductor_spacing`](#param-conductor_spacing) | m | `0.0018` | chosen: two 18 AWG conductors in 0.4 mm insulation, touching | `[1e-05, 1.0]` | physical: a spacing is positive | — |
    | [`insulation_thickness`](#param-insulation_thickness) | m | `0.0004` | chosen: a common hookup-wire wall | `[1e-05, 0.01]` | physical: a thickness is positive | — |
    | [`insulation_thermal_resistivity`](#param-insulation_thermal_resistivity) | K·m/W | `5.0` | typical: PVC insulation, IEC 60287-2-1 Table 1 | — | — | IEC_60287_2_1 |
    | [`insulation_temperature_rating`](#param-insulation_temperature_rating) | °C | `80.0` | chosen: a common PVC hookup-wire rating; read your wire's own | `[-50.0, 400.0]` | chosen: a common PVC hookup-wire rating; read your wire's own | — |
    | [`conductor_volumetric_heat_capacity`](#param-conductor_volumetric_heat_capacity) | J/(m³·K) | `3422650.0` | typical: copper: 8890 kg/m³ × 385 J/(kg·K) | — | — | BERGMAN_2011 |
    | [`surface_emissivity`](#param-surface_emissivity) | — | `0.9` | chosen: a dull PVC or rubber jacket | `[0.0, 1.0]` | physical: an emissivity lies in \[0, 1\] | — |
