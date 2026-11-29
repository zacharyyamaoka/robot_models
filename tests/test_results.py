"""Device-free contract for the data returned by skill identification."""

import json
from dataclasses import FrozenInstanceError

import pytest

from robot_msgs import Msg
from robot_msgs.geometry import PoseStamped
from robot_msgs.shape import Plane
from robot_msgs.trajectory import JointLimits
from robot_models.homing import types as homing
from robot_models import results


CAMERA_POSE = PoseStamped.from_xyz_rpy(1.2, -0.4, 0.6, 0.0, 0.2, 0.0, "base", 10.0)
JOINT_LIMITS = JointLimits(joint_names=("shoulder",), max_velocity=[2.1], max_effort=[3.2])


@pytest.mark.parametrize(
    "result",
    [
        results.GraspResult(held=True, gap_mm=19.0, slip=False),
        results.ReleaseResult(claw_empty=True),
        results.HoverResult(gates={"SEEN": True}, lateral_error_m=0.0002, vertical_error_m=0.0003),
        results.ReadyResult(joint_error_rad={"shoulder": -0.02}, min_stop_clearance_rad={"shoulder": 0.15}),
        results.ClawCalibration(pad_mm=0.2, range=1.53, closed_stop_rad=-0.1),
        results.PayloadMass(mass_kg=0.15),
        results.TurnResolution(turns={"shoulder": -2}, ambiguous=("wrist",)),
        results.SignVerdict(joint="shoulder", sign=-1, verdict="agree"),
        results.KinematicCalibration(routine="encoder", parameters={"arm/offset_m": 0.003}, held_out_rms_m=0.0002),
        results.CameraPose(pose=CAMERA_POSE, held_out_rms_px=0.3),
        results.AsBuilt(sticker_poses={"tag-1": CAMERA_POSE}, joint_offsets_rad={"shoulder": 0.006}),
        results.MassParameters(masses_kg={"arm": 0.8}, missing=("wrist",)),
        results.DetentMap(joint="shoulder", cycles_per_rev=50, phase_rad=0.02, amplitude_nm=0.3),
        results.ServoModel(armature_kg_m2=0.012, damping_nm_s_per_rad=0.002, frictionloss_nm=0.03, gravity_nm=0.6),
        results.BeltPlane(plane=Plane([0.01, 0.02, 1.0, -0.3]), frame_id="base", residual_rms_m=0.00015),
        results.ThermalModel(thermal_resistance_k_per_w=2.1, thermal_time_constant_s=18.0, burst_budget_a2s=40.0),
        results.LatencyModel(delay_s=0.012),
        results.Breakaway(positive_nm=0.14, negative_nm=0.13),
        results.JointLimitsReport(limits=JOINT_LIMITS),
        results.Gains(kp=1.1, kd=0.03, ultimate_gain=3.0, ultimate_period_s=0.28),
        results.TrackingReport(rms_error_rad=0.01, peak_error_rad=0.02, joint_rms_error_rad={"shoulder": 0.01}),
        results.StopRate(stops=3, exchanges=40),
        results.SleepResult(asleep=True, braked=True, max_drift_rad=0.02),
    ],
    ids=lambda result: type(result).__name__,
)
def test_results_preserve_typed_fields_and_evidence_on_the_message_wire(result, tmp_path):
    result = result.replace(ok=True, detail="recorded", evidence={"samples": [{"angle_rad": 0.25}]})
    assert isinstance(result, Msg)
    assert type(result).__module__.startswith("robot_models.results.")
    assert type(result).from_dict(json.loads(json.dumps(result.to_dict()))) == result
    assert Msg.load(result.save(tmp_path / "result.npz")) == result
    assert result.evidence["samples"][0] == {"angle_rad": 0.25}
    with pytest.raises(FrozenInstanceError):
        result.ok = False
    with pytest.raises(TypeError):
        result.evidence["samples"][0]["angle_rad"] = 0.0


def test_result_snapshots_caller_owned_mappings_and_preserves_json_keys():
    gate_values = {"SEEN": True}
    evidence = {"capture": {"dtype": "marker", "samples": [1, 2]}}
    result = results.HoverResult(gates=gate_values, evidence=evidence)
    gate_values["SEEN"] = False
    evidence["capture"]["samples"].append(3)
    assert result.gates == {"SEEN": True}
    assert result.evidence["capture"] == {"dtype": "marker", "samples": (1, 2)}
    assert results.HoverResult.from_dict(result.to_dict()) == result
    with pytest.raises(TypeError):
        result.gates["SEEN"] = False


def test_unmeasured_values_and_zero_observations_stay_distinct():
    assert results.PayloadMass().mass_kg is None
    assert results.PayloadMass(mass_kg=0.0).mass_kg == 0.0
    assert results.StopRate().rate is None
    assert results.StopRate(stops=0, exchanges=40).rate == 0.0
    assert results.StopRate(stops=3, exchanges=40).rate == 0.075


def test_existing_homing_records_keep_the_same_type():
    assert results.StopMap is homing.StopMap
    assert results.BacklashModel is homing.BacklashModel
    assert results.JointZero is homing.JointZero
