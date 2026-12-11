"""The switch's standard inside model: `switch_model`, a typed signature (docs/peps/0013) next to joint_model and
camera_model, with the dead-man watchdog as part of the model. Written before the code.

Every driver's twin runs on robot_models' standard model for its type (robot_drivers PEP 0001's rule), so a relay-
switched light's twin (robot_drivers' IdealSwitch, driver_iot_relay's LightPart) pushes on this, as IdealServo pushes
on the rigid joint. Zach, 2026-12-03, on the relay: "the object here is a hardware relay. so its very simple interface
just supports on and off".

    cd ~/bam_ws/src/core/robot_models && uv run --extra test pytest -q tests/test_switch_model.py
"""

from __future__ import annotations

import pytest
from robot_msgs.control import SwitchCommand, SwitchSettings, SwitchState

from robot_models.interfaces import INNER_CONTRACTS, SWITCH_MODEL
from robot_models.interfaces.signatures import (
    SIGNATURES,
    FreeRunning,
    InnerModel,
    Port,
    SteppedSwitch,
    block_of_signature,
    conforms,
    switch_model,
)

DT_S = 0.1
ON = SwitchCommand(name=("lamps",), on=True)
OFF = SwitchCommand(name=("lamps",), on=False)


def lamps(watchdog_timeout: float = 0.0) -> SteppedSwitch:
    return SteppedSwitch(switching=SwitchSettings(watchdog_timeout=watchdog_timeout), name="lamps")


def test_the_signature_reads_as_a_block():
    block = block_of_signature(switch_model)
    assert block.inputs == (Port("command", SwitchCommand | None),)
    assert block.outputs == (Port("returns", SwitchState),)
    assert block.settings == (Port("switching", SwitchSettings),)
    assert block.clock is not None and block.utilities == ("check_comms", "reset")
    assert SIGNATURES["switch_model"] is switch_model


def test_the_record_is_derived_and_registered_as_an_inner_contract():
    assert INNER_CONTRACTS["switch_model"] is SWITCH_MODEL
    assert SWITCH_MODEL.signature is switch_model
    # WHY SwitchCommand and not `SwitchCommand | None`: None is "no command this tick" on the stepped port; a part
    # behind the record is commanded with a SwitchCommand.
    assert (SWITCH_MODEL.command_type, SWITCH_MODEL.read_type, SWITCH_MODEL.settings_type) == (
        SwitchCommand, SwitchState, SwitchSettings)


def test_stepped_switch_conforms_to_the_signature():
    assert conforms(SteppedSwitch, switch_model)


def test_it_is_on_and_off_as_commanded_and_starts_off():
    switch = lamps()
    assert switch(None, dt_s=DT_S).on is False
    assert switch(ON, dt_s=DT_S).on is True
    assert switch(OFF, dt_s=DT_S).on is False
    state = switch(ON, dt_s=DT_S)
    assert state.name == ("lamps",) and state.header.stamp == pytest.approx(4 * DT_S)


def test_another_switchs_command_is_refused():
    with pytest.raises(ValueError, match="lamps"):
        lamps()(SwitchCommand(name=("vacuum",), on=True), dt_s=DT_S)


def test_the_watchdog_switches_it_off_after_the_timeout_with_no_command():
    switch = lamps(watchdog_timeout=1.0)
    switch(ON, dt_s=DT_S)
    states = [switch(None, dt_s=DT_S).on for _ in range(12)]
    # on for the first 0.9 s without a command; off from 1.0 s on, and it stays off
    assert states[:9] == [True] * 9 and states[9:] == [False] * 3


def test_any_command_is_the_keep_alive():
    switch = lamps(watchdog_timeout=1.0)
    for _ in range(50):  # 5 s of the same command every tick: like_keras' re-send of the last command
        assert switch(ON, dt_s=DT_S).on is True


def test_latched_never_times_out():
    switch = lamps(watchdog_timeout=0.0)
    switch(ON, dt_s=DT_S)
    assert all(switch(None, dt_s=DT_S).on for _ in range(10_000))


def test_free_running_holds_the_last_command_so_the_lamps_stay_on():
    now = [0.0]
    model = FreeRunning(lamps(watchdog_timeout=1.0), dt_s=DT_S, clock=lambda: now[0])
    model.write(ON)
    now[0] = 30.0
    assert model.read().on is True


def test_reset_is_off_and_the_clock_restarts():
    switch = lamps()
    switch(ON, dt_s=DT_S)
    switch.reset()
    assert switch(None, dt_s=DT_S).on is False and switch.time_s == pytest.approx(DT_S)


def test_a_firmware_twin_pushes_on_it_through_the_one_adapter():
    inner = InnerModel.of(lamps(watchdog_timeout=2.0))
    assert inner.mode == "stepped"
    inner.push(ON, dt_s=DT_S)
    assert inner.read().on is True
    assert inner.settings() == SwitchSettings(watchdog_timeout=2.0)
