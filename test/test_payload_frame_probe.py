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
