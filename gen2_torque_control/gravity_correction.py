"""
gravity_correction.py
─────────────────────
A pose-dependent torque added to the command in torque mode, to correct
the firmware's own gravity model without changing anything in the
firmware.

In torque mode the firmware drives each joint's sensor reading to (its
gravity estimate + the command). Where its estimate is wrong, the arm
drifts. This adds

    c(q) = Y(q) @ theta + offsets

where Y(q) is pinocchio's gravity regressor (joint torque regressor at zero
velocity and acceleration, links 2..7) for the URDF in the file, and theta
and offsets were fitted (tools/fit_gravity_correction.py) to
    measured torque - ripple correction - firmware gravity estimate
over many poses. The firmware's model is itself a gravity model of the same
arm, so the difference lies in the same linear span.

The fit is only valid with the firmware's gravity model unchanged and the
same gravity payload it was fitted for (payload_nm below); the controller
refuses to start if its gravity_payload differs. The per-joint offsets
assume the torque sensors were zeroed at candle in the same session.

File (JSON):
    {
      "format": 1,
      "urdf": "gen2_kinova_flat.urdf",     # resolved like correction tables
      "joints": [2, 3, 4, 5, 6],            # 1-based joints it may add torque to
      "theta": [... 60 floats ...],         # regressor columns for links 2..7
      "offsets_nm": [... 7 floats ...],
      "payload": [kg, cx, cy, cz],          # SetGravityPayload it was fitted for
      "check_poses": [{"q_deg": [...], "c_nm": [...]}, ...],
      ...metadata...
    }
check_poses are re-evaluated at load: a different URDF or a corrupted file
fails loudly instead of adding wrong torques.
"""

from __future__ import annotations

import json
import math
from typing import Optional, Sequence

FORMAT = 1
N_LINK_PARAMS = 10            # pinocchio's per-link inertial parameters
FIRST_LINK = 2                # regressor columns start at link 2 (link 1 can't carry gravity)
PAYLOAD_TOL = 1e-3
CHECK_TOL_NM = 1e-6


def load_model(urdf_path: str, n_joints: int):
    import pinocchio as pin
    full = pin.buildModelFromUrdf(urdf_path)
    extra = list(range(n_joints + 1, full.njoints))
    return pin.buildReducedModel(full, extra, pin.neutral(full)) if extra else full


def q_from_deg(model, pos_deg: Sequence[float], n_joints: int):
    """SDK degrees -> pinocchio q (radians, no wrapping; continuous joints as
    (cos, sin)) -- the same convention as the bridge's joint_states."""
    import pinocchio as pin
    q = pin.neutral(model)
    for jid in range(1, n_joints + 1):
        j = model.joints[jid]
        a = math.radians(pos_deg[jid - 1])
        if j.nq == 2:
            q[j.idx_q:j.idx_q + 2] = [math.cos(a), math.sin(a)]
        else:
            q[j.idx_q] = a
    return q


def regressor(model, data, pos_deg: Sequence[float], n_joints: int):
    """n_joints x (10 * links 2..n) gravity regressor at pos_deg."""
    import numpy as np
    import pinocchio as pin
    z = np.zeros(model.nv)
    Y = pin.computeJointTorqueRegressor(model, data, q_from_deg(model, pos_deg, n_joints), z, z)
    return Y[:n_joints, (FIRST_LINK - 1) * N_LINK_PARAMS:]


class GravityCorrection:

    def __init__(self, spec: dict, urdf_path: str, n_joints: int, scale: float = 1.0) -> None:
        import numpy as np
        if spec.get("format") != FORMAT:
            raise ValueError(
                f"gravity correction format {spec.get('format')!r}, expected {FORMAT}.")
        if not math.isfinite(scale):
            raise ValueError("gravity_correction_scale must be finite.")
        self.n = n_joints
        self.model = load_model(urdf_path, n_joints)
        self.data = self.model.createData()
        self.theta = np.asarray(spec["theta"], dtype=float)
        self.offsets = np.asarray(spec["offsets_nm"], dtype=float)
        joints = [int(j) for j in spec["joints"]]
        if any(not 1 <= j <= n_joints for j in joints):
            raise ValueError(f"gravity correction joints {joints} outside 1..{n_joints}.")
        self.mask = np.zeros(n_joints)
        self.mask[[j - 1 for j in joints]] = 1.0
        self.payload = [float(v) for v in spec["payload"]]
        self.scale = float(scale)
        cols = (n_joints - FIRST_LINK + 1) * N_LINK_PARAMS
        if self.theta.shape != (cols,) or self.offsets.shape != (n_joints,):
            raise ValueError(f"gravity correction expects {cols} theta values and {n_joints} "
                             f"offsets, got {self.theta.shape[0]} and {self.offsets.shape[0]}.")
        if not (np.all(np.isfinite(self.theta)) and np.all(np.isfinite(self.offsets))):
            raise ValueError("gravity correction has a non-finite value.")
        if not spec.get("check_poses"):
            raise ValueError("gravity correction file has no check_poses.")
        for chk in spec["check_poses"]:
            got = self._unscaled(chk["q_deg"])
            if np.max(np.abs(got - np.asarray(chk["c_nm"]))) > CHECK_TOL_NM:
                raise ValueError(
                    "gravity correction check pose mismatch (wrong URDF or corrupted file): "
                    f"q {chk['q_deg']} gives {np.round(got, 4).tolist()}, file says "
                    f"{chk['c_nm']}.")
        self.meta = {k: v for k, v in spec.items()
                     if k not in ("theta", "offsets_nm", "check_poses")}

    def _unscaled(self, pos_deg):
        Y = regressor(self.model, self.data, pos_deg, self.n)
        return (Y @ self.theta + self.offsets) * self.mask

    def offsets_for(self, pos_deg: Optional[Sequence[float]]) -> list[float]:
        if pos_deg is None or self.scale == 0.0:
            return [0.0] * self.n
        return [self.scale * v for v in self._unscaled(pos_deg)]

    def payload_matches(self, payload: Sequence[float]) -> bool:
        return all(abs(a - b) <= PAYLOAD_TOL for a, b in zip(payload, self.payload))

    def describe(self) -> str:
        js = [j + 1 for j in range(self.n) if self.mask[j]]
        return (f"scale {self.scale:g}; joints {js}; fitted for payload {self.payload}; "
                f"{self.meta.get('summary', '')}")


def load_gravity_correction(path: str, n_joints: int, scale: float = 1.0) -> GravityCorrection:
    """Load a correction file; its URDF is resolved next to the file first, then
    like a correction table (path, installed config/, source config/)."""
    import os
    from gen2_torque_control.torque_correction import resolve_table_path
    with open(path) as f:
        spec = json.load(f)
    urdf = spec.get("urdf", "")
    beside = os.path.join(os.path.dirname(os.path.abspath(path)), urdf)
    urdf_path = beside if os.path.isfile(beside) else resolve_table_path(urdf)
    return GravityCorrection(spec, urdf_path, n_joints, scale)
