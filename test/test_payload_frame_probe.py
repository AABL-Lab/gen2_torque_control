"""payload_frame_probe's fit recovers a known payload frame from a synthetic firmware.

The synthetic firmware computes payload torque by adding a real point mass to
a pinocchio model (not with the probe's own Jacobian rows), so this checks the
probe's linearisation independently.
"""

import importlib.util
import math
import os

import pytest

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")

TOOLS = os.path.join(os.path.dirname(__file__), "..", "tools")
URDF = os.path.expanduser(
    "~/sandbox/src/springcontroller/springcontroller/flat_urdf_files/gen2_kinova_flat.urdf")


def _load_probe():
    spec = importlib.util.spec_from_file_location(
        "payload_frame_probe", os.path.join(TOOLS, "payload_frame_probe.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


probe = _load_probe()
pytestmark = pytest.mark.skipif(not os.path.isfile(URDF), reason="springcontroller URDF not found")

# The hidden truth: payload frame origin and axes in link_7.
TRUE_ORIGIN = np.array([0.0, 0.0, -0.16])
TRUE_R = pin.rpy.rpyToMatrix(math.pi, 0.0, math.pi / 2)    # like j2s7s300_end_effector
POSES_DEG = [
    [180, 230, 180, 120, 180, 230, 0],
    [180, 230, 180, 120, 180, 230, 90],
    [180, 230, 180, 120, 180, 230, 180],
    [90, 200, 200, 150, 250, 140, 45],
    [270, 160, 120, 210, 100, 200, 300],
]


def _fw_estimate(model, pos_deg, payload, sign):
    m = model.copy()
    mass, c = payload[0], np.array(payload[1:])
    if mass:
        p = TRUE_ORIGIN + TRUE_R @ c
        m.inertias[probe.N_JOINTS] = m.inertias[probe.N_JOINTS] + pin.Inertia(
            mass, p, np.zeros((3, 3)))
    q = probe.q_from_deg(m, pos_deg)
    return sign * pin.computeGeneralizedGravity(m, m.createData(), q)


def _entries(model, sign=1.0, offset=0.1):
    out = []
    for pos in POSES_DEG:
        out.append({"offset_m": offset, "variants": [
            {"name": n, "payload": p, "position_deg": pos, "measured": [0.0] * 7,
             "estimate": list(_fw_estimate(model, pos, p, sign)), "estimate_std": [0.0] * 7}
            for n, p in probe.test_payloads(offset)]})
    return out


@pytest.fixture(scope="module")
def model():
    return probe.load_arm_model(URDF)


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_fit_recovers_payload_frame(model, sign):
    fits = probe.fit_variants(model, _entries(model, sign))
    assert fits["m1"][0] == pytest.approx(sign, abs=1e-6)
    assert fits["m2"][0] == pytest.approx(2 * sign, abs=1e-6)
    for name in ("m1", "x", "y", "z"):
        assert np.max(fits[name][2]) < 1e-6
    origin, R = probe.payload_frame(fits, 0.1)
    np.testing.assert_allclose(origin, TRUE_ORIGIN, atol=1e-6)
    np.testing.assert_allclose(R, TRUE_R, atol=1e-6)


def test_one_pose_flags_unobservable_direction(model):
    fits = probe.fit_variants(model, _entries(model)[:1])
    sv = fits["m1"][3]
    assert sv[-1] < 0.1 * sv[0]


def test_base_model_check_picks_matching_hypothesis(model):
    checks = probe.base_model_check(model, _entries(model))
    (as_is_a, as_is_rms), (_, no_ee_rms) = checks.values()
    assert as_is_a == pytest.approx(1.0, abs=1e-6)
    assert np.max(as_is_rms) < 1e-6 < np.max(no_ee_rms)


def test_record_report_runs(model, capsys):
    probe._report_record(_entries(model)[0])
    assert "Change in the firmware's gravity estimate" in capsys.readouterr().out


def test_analyze_end_to_end(model, tmp_path, capsys):
    import json
    import types
    log = tmp_path / "log.jsonl"
    log.write_text("".join(json.dumps(e) + "\n" for e in _entries(model)))
    probe.analyze(types.SimpleNamespace(log=str(log), urdf=URDF))
    out = capsys.readouterr().out
    assert "Payload frame origin in link_7:" in out
    assert "WARNING" not in out


# fit-payload: the real end effector, as extra mass in the payload frame
# (which TRUE_ORIGIN/TRUE_R put at j2s7s300_end_effector, as on arm -0).
TRUE_PAYLOAD = [0.56, 0.0, 0.0, -0.16]


def _real_entries(model, poses=POSES_DEG):
    out = []
    for pos in poses:
        measured = list(_fw_estimate(model, pos, TRUE_PAYLOAD, 1.0))
        out.append({"offset_m": 0.1, "variants": [
            {"name": "zero", "payload": [0.0] * 4, "position_deg": pos,
             "measured": measured, "estimate": list(_fw_estimate(model, pos, [0.0] * 4, 1.0)),
             "estimate_std": [0.0] * 7}]})
    return out


def test_frame_in_link7_matches_probe_truth(model):
    o, R = probe.frame_in_link7(model, "j2s7s300_end_effector")
    np.testing.assert_allclose(o, TRUE_ORIGIN, atol=1e-9)
    np.testing.assert_allclose(R, TRUE_R, atol=1e-9)


def test_fit_payload_recovers_real_payload(model):
    o, R = probe.frame_in_link7(model, "j2s7s300_end_effector")
    A, b = probe.payload_problem(model, _real_entries(model), o, R)
    joints = [1, 2, 3, 4, 5]
    fit = probe.fit_payload_params(A, b, joints, [0, 3])
    np.testing.assert_allclose(fit, TRUE_PAYLOAD, atol=1e-6)
    assert np.max(probe.payload_rms(A, b, fit, joints)) < 1e-6
    full = probe.fit_payload_params(A, b, joints, [0, 1, 2, 3])
    np.testing.assert_allclose(full, TRUE_PAYLOAD, atol=1e-6)
    # Mass-only can't reproduce a CoM off the frame origin.
    mass_only = probe.fit_payload_params(A, b, joints, [0])
    assert np.max(probe.payload_rms(A, b, mass_only, joints)) > 0.05


def test_fit_payload_cli_with_heldout(model, tmp_path, capsys):
    import json
    import types
    fit_log, held_log = tmp_path / "fit.jsonl", tmp_path / "held.jsonl"
    fit_log.write_text("".join(json.dumps(e) + "\n" for e in _real_entries(model, POSES_DEG[:4])))
    held_log.write_text("".join(json.dumps(e) + "\n" for e in _real_entries(model, POSES_DEG[4:])))
    probe.fit_payload(types.SimpleNamespace(
        logs=[str(fit_log)], validate=[str(held_log)], urdf=URDF, frame="j2s7s300_end_effector",
        joints=[2, 3, 4, 5, 6], full=False, compare=[[0.55, 0.0, 0.0, 0.0]]))
    out = capsys.readouterr().out
    assert "[ 0.560,   0.000,   0.000,  -0.160]" in out
    assert "held-out rms" in out


def test_analyze_checks_negative_offset(model, tmp_path, capsys):
    import json
    import types
    log = tmp_path / "log.jsonl"
    log.write_text("".join(json.dumps(e) + "\n" for e in _entries(model)))
    probe.analyze(types.SimpleNamespace(log=str(log), urdf=URDF))
    assert "Negative z offset lands 0.0 mm from origin - d*z (ok)" in capsys.readouterr().out


# gravity-type: which model the firmware uses, switching back afterwards.
M_EST = [0.2, 10.0, -3.0, 5.0, 0.5, 1.0, 0.0]
O_EST = [0.2, 11.0, -2.5, 6.0, 0.4, 1.3, 0.0]


@pytest.mark.parametrize("start,expect", [
    (M_EST, "MANUAL_INPUT"),
    (O_EST, "OPTIMAL"),
    ([0.2, 10.3, -2.8, 5.3, 0.47, 1.1, 0.0], "MANUAL_INPUT"),   # neither: closer one
])
def test_classify_gravity_type(start, expect):
    restore, why = probe.classify_gravity_type(start, M_EST, O_EST)
    assert restore == expect
    if start not in (M_EST, O_EST):
        assert "uncertain" in why


def test_classify_identical_models():
    restore, why = probe.classify_gravity_type(M_EST, M_EST, list(M_EST))
    assert restore == "" and "same estimate" in why


class _TypeArm:
    """Just enough SDK for gravity_type(): the estimate follows the selected type."""
    def __init__(self, current):
        self.type = current
        self.types_set = []
        self.closed = False

    def get_angular_position(self):
        return [180.0, 230, 180, 120, 180, 230, 0]

    def get_angular_force(self):
        return [0.0] * 7

    def get_angular_torque_gravity_estimation(self):
        return list(M_EST if self.type == 0 else O_EST)

    def set_gravity_type(self, t):
        self.type = t
        self.types_set.append(t)

    def close_api(self):
        self.closed = True


@pytest.mark.parametrize("current", [0, 1])
def test_gravity_type_switches_back(monkeypatch, capsys, current):
    import types
    arm = _TypeArm(current)
    monkeypatch.setattr(probe, "_open_arm", lambda lib: (arm, types.SimpleNamespace(serial="X")))
    probe.gravity_type(types.SimpleNamespace(lib_dir="", settle_sec=0, samples=2,
                                             sample_period=0))
    assert arm.types_set == [0, 1, current]       # MANUAL, OPTIMAL, then back
    assert arm.type == current and arm.closed
    assert "matches the start to 0.000 N*m (ok)" in capsys.readouterr().out
