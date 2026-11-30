"""The cable type's code (electrical/cable): oracles from cited tables and values worked by hand.

The ladder, its generic part and its docs are judged with every other type by test_ladders_acceptance.py,
test_generic.py and test_type_docs.py.
"""

from __future__ import annotations

import math
import re
from pathlib import Path

import pytest

from robot_models.electrical.cable import Cable, can_fd_pair, ethernet_100base_tx, motor_phase, power_pair, usb2
from robot_models.electrical.cable import gauge
from robot_models.electrical.cable.kinds import thermistor_pair

INSULATION = dict(insulation_thickness=0.4e-3, insulation_temperature_rating=80.0)

# NBS Handbook 100 (1966) Table 11, "Wire table, standard annealed copper, American Wire Gage, metric units":
# Ω/km at 20 °C, 75 °C and 200 °C. An oracle independent of the model's formula (the table is tabulated, 3-4 s.f.).
NBS_TABLE_11 = {
    10: (3.277, 3.985, 5.595),
    18: (21.0, 25.5, 35.8),
}


def test_18_awg_one_metre_at_20c_matches_the_nbs_table():
    wire = power_pair("w", awg=18, length=1.0, **INSULATION)
    assert wire.conductor_resistance(20.0) == pytest.approx(NBS_TABLE_11[18][0] / 1000.0, rel=5e-3)
    assert wire.conductor_resistance(20.0) == pytest.approx(0.020948, rel=1e-4)  # 1/58e6 / (π/4·1.0237e-3²)


@pytest.mark.parametrize("awg", sorted(NBS_TABLE_11))
def test_resistance_rises_with_temperature_as_the_nbs_table_does(awg):
    wire = power_pair("w", awg=awg, length=1000.0, **INSULATION)
    for temperature, ohms in zip((20.0, 75.0, 200.0), NBS_TABLE_11[awg]):
        assert wire.conductor_resistance(temperature) == pytest.approx(ohms, rel=5e-3), temperature


@pytest.mark.parametrize("row", gauge.POWERSTREAM_ROWS, ids=lambda row: f"{row[0]}awg")
def test_the_awg_geometry_matches_the_ampacity_tables_own_area_and_resistance(row):
    awg, area_mm2, ohm_per_km, _ = row
    assert gauge.awg_cross_section(awg) * 1e6 == pytest.approx(area_mm2, rel=0.015)
    wire = power_pair("w", awg=awg, length=1000.0, **INSULATION)
    assert wire.conductor_resistance(20.0) == pytest.approx(ohm_per_km, rel=5e-3)


def test_voltage_drop_round_a_pair_by_hand():
    feed = power_pair("feed", awg=18, length=2.0, **INSULATION)
    # 10 A × (2 conductors × 2 m × 0.020948 Ω/m) = 0.83791 V at 20 °C; × (1 + 0.00393·40) at 60 °C
    assert feed.voltage_drop(10.0) == pytest.approx(0.83791, rel=1e-4)
    assert feed.voltage_drop(10.0, temperature=60.0) == pytest.approx(0.83791 * 1.1572, rel=1e-4)


def test_loop_inductance_by_hand():
    wire = power_pair("w", awg=18, length=1.0, **INSULATION)
    r = wire.conductor_diameter / 2.0
    spacing = 2.0 * r * math.cosh(1.0)  # arccosh(s/2r) = 1, so L = (μ0/π)·(1/4 + 1) = 4e-7·1.25 = 0.5 µH per metre
    assert wire.loop_inductance(spacing) == pytest.approx(0.5e-6, rel=1e-9)
    assert wire.supply_spike(1e6, spacing) == pytest.approx(0.5, rel=1e-9)  # 1 A/µs across 0.5 µH
    assert 0.3e-6 < wire.loop_inductance() < 1.2e-6  # touching insulations: the textbook pair's range
    with pytest.raises(ValueError):
        wire.loop_inductance(spacing=r)


def test_ampacity_is_the_cited_table_times_the_nec_bundling_factor():
    assert power_pair("w", awg=18, length=1.0, **INSULATION).ampacity() == 16.0  # two loaded: no derate
    assert motor_phase("w", awg=18, length=1.0, **INSULATION).ampacity() == 16.0  # three loaded: no derate
    bundled = power_pair("w", awg=18, length=1.0, current_carrying_conductors=6, **INSULATION)
    assert bundled.ampacity() == pytest.approx(16.0 * 0.80)
    assert [gauge.bundling_factor(n) for n in (1, 3, 4, 6, 7, 9, 10, 20, 21, 30, 31, 40, 41, 99)] == [
        1.0, 1.0, 0.8, 0.8, 0.7, 0.7, 0.5, 0.5, 0.45, 0.45, 0.4, 0.4, 0.35, 0.35]
    with pytest.raises(ValueError, match="no cited free-air ampacity"):
        power_pair("w", awg=30, length=1.0, **INSULATION).ampacity()


def test_signal_kinds_carry_their_cited_length_limits():
    can = can_fd_pair("bus", awg=24, length=30.0, **INSULATION)
    assert can.max_length(1e6) == 40.0 and can.length_ok(1e6)
    assert can.max_length(0.8e6) == 40.0  # between rows: the faster row's shorter length
    assert can.max_length(0.5e6) == 100.0 and can.max_length(0.05e6) == 1000.0
    assert not can_fd_pair("bus", awg=24, length=41.0, **INSULATION).length_ok(1e6)
    with pytest.raises(ValueError, match="no cited length"):
        can.max_length(2e6)
    with pytest.raises(ValueError, match="bit_rate"):
        can.max_length()
    assert usb2("cam", awg=28, length=5.0, **INSULATION).length_ok()
    assert not usb2("cam", awg=28, length=5.5, **INSULATION).length_ok()
    assert ethernet_100base_tx("eth", awg=24, length=100.0, **INSULATION).max_length() == 100.0
    for cable in (power_pair("p", awg=18, length=9.0, **INSULATION), motor_phase("m", awg=18, length=9.0, **INSULATION),
                  thermistor_pair("t", awg=28, length=9.0, **INSULATION)):
        assert cable.max_length() is None and cable.length_ok()


def test_a_cable_refuses_what_it_has_no_cited_constants_for():
    with pytest.raises(ValueError, match="copper"):
        Cable(name="x", kind="custom", conductor_count=1, cross_section=1e-6, length=1.0, insulation_thickness=1e-4,
              insulation_temperature_rating=80.0, conductor_material="aluminium")
    ptfe = power_pair("x", awg=18, length=1.0, insulation_material="ptfe", **INSULATION)
    with pytest.raises(ValueError, match="state insulation_thermal_resistivity"):
        ptfe.insulation_resistivity
    assert power_pair("x", awg=18, length=1.0, insulation_material="ptfe", insulation_thermal_resistivity=4.0,
                      **INSULATION).insulation_resistivity == 4.0


ROOT = Path(__file__).resolve().parents[1]
# WHY two places: this repo is checked out on its own (beside bam_ws) or inside bam_ws/src/core (beside src/dev).
SPLICE_LIBRARY = next((path for path in (ROOT.parent.parent / "dev/splice/src/engine/library.ts",
                                         ROOT.parent / "bam_ws/src/dev/splice/src/engine/library.ts") if path.is_file()),
                      ROOT / "no-splice-checkout")


@pytest.mark.skipif(not SPLICE_LIBRARY.is_file(), reason="Splice's checkout is not beside this one")
def test_the_ampacity_rows_are_splices_rows():
    """One truth: the same (awg, mm², Ω/km, A) rows Splice's wire checks read, from the same source."""
    text = SPLICE_LIBRARY.read_text(encoding="utf-8")
    block = text[text.index("WIRE_ROWS"):text.index("]\n", text.index("WIRE_ROWS")) + 1]
    rows = tuple(tuple(float(x) for x in m) for m in re.findall(r"\[(\d+), ([\d.]+), ([\d.]+), ([\d.]+)\]", block))
    assert rows == tuple(tuple(float(x) for x in row) for row in gauge.POWERSTREAM_ROWS)
    assert gauge.POWERSTREAM_URL in text
