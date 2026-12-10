"""Each contract's page names only fields its message types have, and the checker catches every way one can be wrong.

Held red: each planted page below breaks one rule and must be reported, so a checker that passes everything cannot pass
this file (docs/peps/0007-page-described-as-data.md).
"""

from __future__ import annotations

import dataclasses

import pytest
from robot_msgs import Msg

from robot_models.interfaces import (
    CAMERA_HYPERSPECTRAL,
    CAMERA_RGB,
    CAMERA_RGBD,
    COMPUTE,
    CONTRACTS,
    ENCODER,
    SERVO,
    ComputerSettings,
    ComputerState,
    IdealComputer,
)
from robot_models.interfaces.page import (
    Children,
    CommandForm,
    Custom,
    Field,
    Link,
    Page,
    Plot,
    Section,
    SettingsForm,
    Stream,
    Values,
    check_page,
    page_problems,
    resolve,
)

PAGED = [SERVO, CAMERA_RGB, CAMERA_RGBD, CAMERA_HYPERSPECTRAL, COMPUTE]


@pytest.mark.parametrize("contract", PAGED, ids=lambda c: c.key)
def test_every_standard_page_fits_its_contract(contract) -> None:
    assert page_problems(contract) == []
    check_page(contract)


def test_a_contract_without_a_page_is_a_problem_never_a_pass() -> None:
    unpaged = [c for c in CONTRACTS.values() if c.page is None]
    assert unpaged, "every contract has a page now: drop this test's premise"
    for contract in unpaged:
        assert page_problems(contract) == [f"{contract.key} has no page"]


def _one(panel, *, title: str = "S") -> Page:
    return Page("planted", (Section(title, (panel,)),))


PLANTED = [
    ("a field the state does not have", SERVO, _one(Values(title="v", fields=(Field("torque", "N.m"),))), "no field 'torque'"),
    ("a nested field that is not there", COMPUTE, _one(Plot(title="p", fields=(Field("cpu.voltage", "V"),))),
     "no field 'voltage'"),
    ("a path through a list", COMPUTE, _one(Values(title="v", fields=(Field("gpus.temperature", "degC"),))),
     "is not a message with fields"),
    ("a plot of text", COMPUTE, _one(Plot(title="p", fields=(Field("name", "1"),))), "not a number"),
    ("an rgb stream of a depth frame field", CAMERA_RGBD, _one(Stream(title="s", field="header", show="image")), "streams"),
    ("a spectral stream on an rgb camera", CAMERA_RGB, _one(Stream(title="s", field="", show="spectral")), "streams"),
    ("children of a single message", COMPUTE, _one(Children(title="c", field="cpu", page=Page("x"))), "not a tuple of messages"),
    ("a child page with a missing field", COMPUTE,
     _one(Children(title="c", field="gpus", page=_one(Values(title="v", fields=(Field("rpm", "rpm"),))))), "no field 'rpm'"),
    ("children told apart by a missing field", COMPUTE,
     _one(Children(title="c", field="fans", name_field="label", page=_one(Values(title="v", fields=("rpm",))))),
     "no field 'label'"),
    ("a link from a number", SERVO, _one(Link(title="l", field="seq")), "not a name"),
    ("a command form on a sensor", COMPUTE, _one(CommandForm(title="c")), "this contract has none"),
    ("a command form naming a missing field", SERVO, _one(CommandForm(title="c", fields=("torque",))), "no field 'torque'"),
    ("a settings form naming a missing field", ENCODER, _one(SettingsForm(title="s", fields=("gain",))), "no field 'gain'"),
    ("a page with no panel", SERVO, Page("empty"), "no panel"),
]


@pytest.mark.parametrize(("contract", "page", "said"), [p[1:] for p in PLANTED], ids=[p[0] for p in PLANTED])
def test_a_wrong_page_is_reported(contract, page, said) -> None:
    problems = page_problems(contract, page)
    assert any(said in problem for problem in problems), problems
    with pytest.raises(ValueError, match="does not fit"):
        check_page(contract, page)


def test_panels_refuse_what_they_cannot_be() -> None:
    with pytest.raises(ValueError, match="needs a unit"):
        Plot(title="p", fields=("cpu.load",))
    with pytest.raises(ValueError, match="only shows data"):
        Values(title="v", fields=("name",), side_effect="moves")
    with pytest.raises(ValueError, match="source"):
        Values(title="v", fields=("name",), source="readings")
    with pytest.raises(TypeError, match="tuple of fields"):
        Values(title="v", fields="name")
    with pytest.raises(ValueError, match="repeat"):
        Section("s", (Values(title="v", fields=("a",)), Values(title="v", fields=("b",))))
    with pytest.raises(ValueError, match="show"):
        Stream(title="s", show="video")
    with pytest.raises(ValueError, match="to"):
        Link(title="l", field="name", to="usb_port")  # the connection tree is RobotDx's, never a link target


def test_side_effects_say_what_a_panel_does() -> None:
    effects = {type(p).__name__: p.side_effect for p in SERVO.page.panels()}
    assert effects == {"Link": "query", "Plot": "query", "Values": "query", "CommandForm": "moves", "SettingsForm": "changes"}
    assert {p.side_effect for p in COMPUTE.page.panels()} == {"query", "changes"}  # read only: nothing moves


def test_a_part_adds_its_own_panel_on_top_and_the_standard_page_stays() -> None:
    gimbal = Section("Gimbal", (Custom(title="Pan and tilt", plugin="obsbot.gimbal_pad", side_effect="moves"),))
    page = CAMERA_RGB.page.add(gimbal)
    assert page.sections[:-1] == CAMERA_RGB.page.sections and page.sections[-1] == gimbal
    assert page_problems(CAMERA_RGB, page) == []


def test_every_camera_page_differs_only_in_its_stream() -> None:
    pages = [c.page for c in (CAMERA_RGB, CAMERA_RGBD, CAMERA_HYPERSPECTRAL)]
    assert len({p.sections[1:] for p in pages}) == 1
    assert len({p.sections[0] for p in pages}) == 3


def test_resolve_walks_nested_messages() -> None:
    assert resolve(ComputerState, "cpu.temperature") is float
    assert resolve(ComputerState, "") is ComputerState
    with pytest.raises(KeyError):
        resolve(ComputerState, "cpu.nothing")


# ---------------------------------------------------------------------------------------------------- the COMPUTE state


def test_compute_is_read_only_and_its_state_is_a_tree() -> None:
    assert COMPUTE.command_type is None and "command" not in COMPUTE.calls
    assert "identify" not in COMPUTE.utilities
    state = IdealComputer("host").read()
    assert len(state.cpu.load) == state.cpu.logical_cores
    assert [type(s).__name__ for s in (state.gpus[0], state.fans[0], state.disks[0], state.networks[0], state.usb_buses[0])] == [
        "GpuState", "FanState", "DiskState", "NetworkState", "UsbBusState"]
    assert state.disks[0].read_rate is None, "a rate needs two samples: None on the first read"
    assert IdealComputer("host").read().replace() == state


def test_compute_messages_round_trip_and_are_robot_msgs_messages() -> None:
    # WHY Msg (robotparts PEP 0010 §6 component.wire): like_keras lays out any robot_msgs Msg on the wire.
    computer = IdealComputer("host")
    computer.read()
    state = computer.read()
    assert isinstance(state, Msg) and issubclass(ComputerSettings, Msg)
    assert ComputerState.from_dict(state.to_dict()) == state
    back = computer.configure(ComputerSettings(sample_period=0.5))
    assert ComputerSettings.from_dict(back.to_dict()) == back


def test_compute_state_refuses_a_bad_tree() -> None:
    state = IdealComputer("host").read()
    with pytest.raises(ValueError, match="repeat"):
        state.replace(fans=(state.fans[0], state.fans[0]))
    with pytest.raises(TypeError, match="GpuState"):
        state.replace(gpus=(state.fans[0],))
    with pytest.raises(ValueError, match="logical cores"):
        state.replace(cpu=dataclasses.replace(state.cpu, logical_cores=99))
    with pytest.raises(ValueError, match="NaN"):
        state.replace(uptime=float("nan"))
