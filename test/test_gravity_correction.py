"""Gravity correction: fitting, the payload conversion, the runtime model, and the controller."""

import copy
import importlib.util
import json
import os

import pytest

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")

from fake_sdk import FakeSdk  # noqa: E402
from gen2_torque_control import gravity_correction as gc  # noqa: E402
from gen2_torque_control.controller import ControllerConfig, Gen2Controller  # noqa: E402
from gen2_torque_control.torque_correction import (  # noqa: E402
    AngleTable, TorqueCorrection, resolve_table_path,
)

HERE = os.path.dirname(__file__)
CONFIG = os.path.join(HERE, "..", "config")
URDF = os.path.join(CONFIG, "gen2_kinova_flat.urdf")
ARM0 = os.path.join(CONFIG, "gravity_correction_arm0.json")

spec_ = importlib.util.spec_from_file_location(
    "fit_gravity_correction", os.path.join(HERE, "..", "tools", "fit_gravity_correction.py"))
fitmod = importlib.util.module_from_spec(spec_)
spec_.loader.exec_module(fitmod)

POSES = [
    [156, 160, 158, 182, 280, 184, 142], [156, 157, 125, 189, 225, 204, 165],
    [156, 127, 98, 229, 164, 143, 171], [156, 179, 84, 118, 79, 172, 104],
    [156, 140, 39, 209, 124, 90, 58], [156, 168, 20, 265, 205, 117, 181],
    [156, 136, 64, 200, 310, 243, 287], [156, 160, 125, 112, 243, 166, 70],
    [156, 219, 150, 123, 3, 259, 14], [156, 235, 200, 213, 67, 283, 310],
    [156, 213, 244, 191, 79, 280, 288], [156, 239, 283, 256, 123, 205, 282],
]


@pytest.fixture(scope="module")
def model():
    return gc.load_model(URDF, 7)


def test_payload_torque_matches_a_real_point_mass(model):
    """The tool's Jacobian formula vs adding the mass to link 7 for real."""
    data = model.createData()
    payload = [0.7, 0.01, -0.02, -0.15]
    fid = model.getFrameId(fitmod.PAYLOAD_FRAME)
    for pose in POSES[:4]:
        q = gc.q_from_deg(model, pose, 7)
        heavy = model.copy()
        # payload frame placement in link 7's (joint 7's) frame
        pl = model.frames[fid].placement
        c7 = pl.act(np.array(payload[1:]))
        heavy.inertias[7] = heavy.inertias[7] + pin.Inertia(payload[0], c7, np.zeros((3, 3)))
        want = (pin.computeGeneralizedGravity(heavy, heavy.createData(), q)
                - pin.computeGeneralizedGravity(model, model.createData(), q))
        got = fitmod.payload_torque(model, data, pose, payload)
        np.testing.assert_allclose(got, want, atol=1e-9)


def _rows(model, theta, offs, ripple, labels=None):
    """Synthetic sweep rows: the firmware's estimate (which includes whatever
    payload it held) is off from the true torque by exactly Y theta + offs,
    and the sensor adds the ripple."""
    data = model.createData()
    rows = []
    rng = np.random.default_rng(0)
    for i, q in enumerate(POSES):
        est = rng.normal(0, 5, 7)
        truth = gc.regressor(model, data, q, 7) @ theta + offs
        meas = est + truth + np.asarray(ripple.offsets(q, 7))
        label = labels[i] if labels else ("holdout" if i % 4 == 3 else "fit")
        rows.append({"label": label, "q": q, "meas": meas, "est": est})
    return rows


def test_fit_recovers_correction_and_converts_payload(model):
    data = model.createData()
    rng = np.random.default_rng(1)
    theta = rng.normal(0, 0.05, 60)
    offs = np.array([0, 0.4, -0.3, 0.2, 0.05, -0.1, 0])
    ripple = TorqueCorrection({3: AngleTable((60.0, 300.0), (1.0, -1.0))}, 1.0, [0, 2, 4, 6])
    rec, op = [0.56, 0, 0, -0.159], [0.3, 0, 0, -0.05]
    rows = _rows(model, theta, offs, ripple)
    th, of, rank, report, C = fitmod.fit(model, data, rows, ripple, rec, op,
                                         [2, 3, 4, 5, 6], True)
    assert rank == 17
    assert max(report["holdout"]["rms_after_nm"]) < 1e-6
    # Enabling with payload `op` instead of `rec` changes the firmware's estimate by
    # payload(op) - payload(rec), so the correction must undo that too.
    for r, c in zip(rows, C):
        want = (gc.regressor(model, data, r["q"], 7) @ theta + offs
                + fitmod.payload_torque(model, data, r["q"], rec)
                - fitmod.payload_torque(model, data, r["q"], op))
        np.testing.assert_allclose(c[1:6], want[1:6], atol=1e-6)
        assert c[0] == 0 and c[6] == 0              # only joints 2-6


def _spec(model, theta=None, payload=(0.56, 0, 0, -0.159), joints=(2, 3, 4, 5, 6)):
    theta = np.zeros(60) if theta is None else theta
    offs = np.array([0, 0.5, 0, 0, 0, 0, 0])
    q = POSES[0]
    Y = gc.regressor(model, model.createData(), q, 7)
    c = (Y @ theta + offs) * np.isin(np.arange(1, 8), joints)
    return {"format": 1, "urdf": "gen2_kinova_flat.urdf", "joints": list(joints),
            "theta": theta.tolist(), "offsets_nm": offs.tolist(), "payload": list(payload),
            "recorded_payload_checked": True,
            "check_poses": [{"q_deg": q, "c_nm": c.tolist()}]}


def test_runtime_matches_fit_and_checks_poses(model):
    theta = np.random.default_rng(2).normal(0, 0.05, 60)
    spec = _spec(model, theta)
    g = gc.GravityCorrection(spec, URDF, 7, scale=0.5)
    want = 0.5 * np.asarray(spec["check_poses"][0]["c_nm"])
    np.testing.assert_allclose(g.offsets_for(POSES[0]), want, atol=1e-12)
    assert g.offsets_for(None) == [0.0] * 7
    bad = copy.deepcopy(spec)
    bad["check_poses"][0]["c_nm"][1] += 0.01
    with pytest.raises(ValueError, match="check pose mismatch"):
        gc.GravityCorrection(bad, URDF, 7)
    for key, val in (("format", 2), ("theta", [0.0] * 59), ("joints", [8])):
        broken = copy.deepcopy(spec)
        broken[key] = val
        with pytest.raises(ValueError):
            gc.GravityCorrection(broken, URDF, 7)


def test_arm0_file_loads():
    path = resolve_table_path("gravity_correction_arm0.json")
    g = gc.load_gravity_correction(path, 7)
    assert g.payload_matches([0.56, 0, 0, -0.159])
    assert not g.payload_matches([0.55, 0, 0, 0])
    assert g.offsets_for([156, 180, 180, 180, 180, 180, 180])[0] == 0.0     # joint 1 untouched


class _Log:
    def __init__(self):
        self.lines = []

    def info(self, m):
        self.lines.append(m)

    def warn(self, m):
        self.lines.append(m)

    def error(self, m):
        self.lines.append(m)


def _make(tmp_path, model, payload=(0.56, 0, 0, -0.159), scale=1.0, checked=True):
    theta = np.random.default_rng(3).normal(0, 0.05, 60)
    spec = _spec(model, theta)
    spec["recorded_payload_checked"] = checked
    (tmp_path / "gc.json").write_text(json.dumps(spec))
    (tmp_path / "gen2_kinova_flat.urdf").write_text(open(URDF).read())
    sdk = FakeSdk()
    sdk.position = list(POSES[0])
    feedback, log = [], _Log()
    ctrl = Gen2Controller(lambda: sdk, ControllerConfig(
        gravity_correction_file=str(tmp_path / "gc.json"), gravity_correction_scale=scale,
        gravity_payload=list(payload)), log, lambda e: None, lambda s: None, feedback.append)
    assert ctrl._connect()
    ctrl.set_torque_command([0.0] * 7)
    return ctrl, sdk, feedback, log, np.asarray(spec["check_poses"][0]["c_nm"])


def test_controller_adds_gravity_correction(tmp_path, model):
    ctrl, sdk, feedback, log, c = _make(tmp_path, model, scale=0.5)
    assert any("Gravity correction from" in line for line in log.lines)
    ctrl.step()
    assert "send_angular_torque_command" not in sdk.calls
    np.testing.assert_allclose(feedback[-1].gravity_correction_nm, 0.5 * c, atol=1e-9)
    assert ctrl.enable()[0]
    ctrl.set_torque_command([0.25] * 7)
    ctrl.step()
    np.testing.assert_allclose(sdk.last_torque_cmd, 0.25 + 0.5 * c, atol=1e-9)


def test_controller_refuses_payload_mismatch(tmp_path, model):
    with pytest.raises(ValueError, match="fitted for gravity payload"):
        _make(tmp_path, model, payload=(0.55, 0, 0, 0))


def test_unchecked_payload_warns(tmp_path, model):
    *_, log, _ = _make(tmp_path, model, checked=False)
    assert any("provisional" in line for line in log.lines)


def test_infer_recorded_payload(model):
    spec2 = importlib.util.spec_from_file_location(
        "infer_recorded_payload",
        os.path.join(HERE, "..", "tools", "infer_recorded_payload.py"))
    inf = importlib.util.module_from_spec(spec2)
    spec2.loader.exec_module(inf)
    data = model.createData()
    held = [0.56, 0, 0, -0.159]
    q = POSES[9]
    qp = [a + 0.7 for a in q]          # the arm stops a little off the sweep pose
    grav = lambda p: pin.computeGeneralizedGravity(model, data, gc.q_from_deg(model, p, 7))  # noqa
    sweep = [{"label": "fit", "q": p, "meas": np.zeros(7), "est": np.zeros(7)} for p in POSES]
    sweep[9]["est"] = grav(q) + fitmod.payload_torque(model, data, q, held)
    probe = [{"variants": [{"name": "zero", "position_deg": qp, "estimate": list(grav(qp))}]}]
    (k, i, gap, m, cz, rms, diff, pose_term), = inf.infer(model, data, sweep, probe)
    assert i == 9 and gap == pytest.approx(0.7)
    assert np.abs(pose_term).max() > 0.05             # the pose difference matters...
    assert m == pytest.approx(0.56, abs=1e-6)         # ...and is removed exactly here
    assert cz == pytest.approx(-0.159, abs=1e-6)


def test_candle_constraint_hits_fresh_zero_target(model):
    """With the candle constraint the correction at candle is exactly
    -ripple - firmware estimate there, whatever the candle stops measured."""
    data = model.createData()
    rng = np.random.default_rng(4)
    theta = rng.normal(0, 0.05, 60)
    offs = np.array([0, 0.4, -0.3, 0.2, 0.05, -0.1, 0])
    ripple = TorqueCorrection({}, 1.0, [0, 2, 4, 6])
    rows = _rows(model, theta, offs, ripple, ["fit"] * len(POSES))
    candle = [156, 180, 180, 180, 180, 180, 180]
    est = np.array([0.0, -0.16, -0.21, 0.51, 0.05, 0.29, 0.0])
    # measured long after zeroing: drifted by +0.5 on joint 2 -- must be ignored
    rows.append({"label": "candle_start", "q": candle, "meas": est + 0.5, "est": est})
    rec = [0.56, 0, 0, -0.159]
    target = fitmod.candle_zero_target(rows, ripple, rec, rec, model, data)
    np.testing.assert_allclose(target[1][1:6], -est[1:6], atol=1e-9)
    th, of, rank, rep, C = fitmod.fit(model, data, rows, ripple, rec, rec,
                                      [2, 3, 4, 5, 6], True, target)
    got = gc.regressor(model, data, candle, 7) @ th + of
    np.testing.assert_allclose(got[1:6], -est[1:6], atol=1e-6)
    assert "candle" in rep
