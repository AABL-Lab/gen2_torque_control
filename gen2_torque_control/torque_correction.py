"""
torque_correction.py
────────────────────
Per-joint, angle-indexed torque offsets added to the torque command in
torque mode.

Why: the firmware's torque loop drives each joint's *sensor reading* to
(gravity estimate + command). If a joint's sensor reads true + e(angle), the
joint actually gets (estimate + command - e). Adding e(angle) to the command
cancels that. On arm -0 joint 4 has e = a ~±1.2 N*m ripple repeating every
90 deg of its own angle, independent of load (tools/joint_sweep.py,
2026-11-11/12) -- big enough to swing the forearm on its own in torque mode.

Table file (CSV, '#' comments allowed):

    joint,angle_deg,offset_nm
    4,60.2,-1.48
    4,70.0,-0.98
    ...

joint is 1-based; angle_deg is the SDK's angle (0..360 for the j2s7s300's
joints; continuous joints are wrapped into 0..360 before lookup). Between
table points the offset is interpolated linearly. Outside the table's range
it fades linearly to zero over fade_deg rather than extrapolating -- except
for a continuous joint whose table spans >= 330 deg, which wraps from its
last point to its first.
tools/make_correction_table.py builds a file from joint_sweep.py output.
"""

from __future__ import annotations

import bisect
import csv
import math
import os
from dataclasses import dataclass
from typing import Optional, Sequence

DEFAULT_FADE_DEG = 10.0
# A continuous joint's table spanning at least this much is treated as periodic.
FULL_TURN_SPAN_DEG = 330.0


@dataclass(frozen=True)
class AngleTable:
    angles_deg: tuple[float, ...]
    offsets_nm: tuple[float, ...]
    fade_deg: float = DEFAULT_FADE_DEG
    # Interpolate across the 360 deg wrap (last point -> first point + 360)
    # instead of fading out. TorqueCorrection turns this on for a continuous
    # joint whose table spans the full turn.
    periodic: bool = False

    def __post_init__(self) -> None:
        if len(self.angles_deg) != len(self.offsets_nm) or len(self.angles_deg) < 2:
            raise ValueError("A correction table needs at least 2 (angle, offset) points.")
        if any(b <= a for a, b in zip(self.angles_deg, self.angles_deg[1:])):
            raise ValueError("Correction table angles must be strictly increasing.")
        if not all(math.isfinite(v) for v in self.angles_deg + self.offsets_nm):
            raise ValueError("Correction table has a non-finite value.")
        if self.fade_deg < 0:
            raise ValueError("fade_deg must be >= 0.")
        if self.periodic and self.angles_deg[-1] - self.angles_deg[0] >= 360.0:
            raise ValueError("A periodic table's angles must span less than 360 deg.")

    def offset(self, angle_deg: float) -> float:
        a = self.angles_deg
        o = self.offsets_nm
        if self.periodic:
            angle_deg = a[0] + (angle_deg - a[0]) % 360.0
            if angle_deg > a[-1]:      # across the wrap: last point -> first point + 360
                f = (angle_deg - a[-1]) / (a[0] + 360.0 - a[-1])
                return o[-1] + f * (o[0] - o[-1])
        if angle_deg < a[0]:
            return self._fade(o[0], a[0] - angle_deg)
        if angle_deg > a[-1]:
            return self._fade(o[-1], angle_deg - a[-1])
        i = bisect.bisect_right(a, angle_deg) - 1
        if i >= len(a) - 1:
            return o[-1]
        f = (angle_deg - a[i]) / (a[i + 1] - a[i])
        return o[i] + f * (o[i + 1] - o[i])

    def _fade(self, edge: float, beyond: float) -> float:
        if self.fade_deg == 0 or beyond >= self.fade_deg:
            return 0.0
        return edge * (1.0 - beyond / self.fade_deg)


class TorqueCorrection:
    """Tables for some joints (0-based keys) plus a global scale."""

    def __init__(self, tables: dict[int, AngleTable], scale: float = 1.0,
                 continuous_joints: Sequence[int] = ()) -> None:
        if not math.isfinite(scale):
            raise ValueError("torque_correction_scale must be finite.")
        self.continuous = set(continuous_joints)
        self.tables = {}
        for j, t in tables.items():
            # A continuous joint's table that covers (nearly) a full turn wraps.
            span = t.angles_deg[-1] - t.angles_deg[0]
            if j in self.continuous and span >= FULL_TURN_SPAN_DEG and not t.periodic:
                t = AngleTable(t.angles_deg, t.offsets_nm, t.fade_deg, periodic=True)
            self.tables[j] = t
        self.scale = float(scale)

    def offsets(self, pos_deg: Optional[Sequence[float]], n_joints: int) -> list[float]:
        out = [0.0] * n_joints
        if pos_deg is None or self.scale == 0.0:
            return out
        for j, table in self.tables.items():
            if j < n_joints:
                a = pos_deg[j] % 360.0 if j in self.continuous else pos_deg[j]
                out[j] = self.scale * table.offset(a)
        return out

    def describe(self) -> str:
        parts = [f"joint {j + 1}: {len(t.angles_deg)} points over "
                 f"{t.angles_deg[0]:.0f}..{t.angles_deg[-1]:.0f} deg"
                 f"{' (wraps)' if t.periodic else ''}, offsets "
                 f"{min(t.offsets_nm):+.2f}..{max(t.offsets_nm):+.2f} N*m"
                 for j, t in sorted(self.tables.items())]
        return f"scale {self.scale:g}; " + "; ".join(parts)


def resolve_table_path(name: str) -> str:
    """name as given if it exists (~ expanded); otherwise the package's
    config/ directory -- installed share first, then the source tree. Raises
    FileNotFoundError naming every place tried."""
    path = os.path.expanduser(name)
    tried = [path]
    if os.path.isfile(path):
        return os.path.abspath(path)
    if not os.path.isabs(path):
        dirs = []
        try:
            from ament_index_python.packages import get_package_share_directory
            dirs.append(os.path.join(get_package_share_directory("gen2_torque_control"),
                                     "config"))
        except Exception:
            pass
        dirs.append(os.path.join(os.path.dirname(__file__), "..", "config"))
        for d in dirs:
            candidate = os.path.join(d, path)
            tried.append(os.path.normpath(candidate))
            if os.path.isfile(candidate):
                return os.path.abspath(candidate)
    raise FileNotFoundError(f"Torque correction file {name!r} not found; tried {tried}.")


def load_table_file(path: str, n_joints: int,
                    fade_deg: float = DEFAULT_FADE_DEG) -> dict[int, AngleTable]:
    """{0-based joint: AngleTable} from a correction CSV. Raises ValueError
    with the file and line on anything malformed."""
    points: dict[int, list[tuple[float, float]]] = {}
    with open(path, newline="") as f:
        rows = [(n, r) for n, r in enumerate(csv.reader(f), start=1)
                if r and not r[0].lstrip().startswith("#")]
    if not rows or [c.strip() for c in rows[0][1]] != ["joint", "angle_deg", "offset_nm"]:
        raise ValueError(f"{path}: first non-comment line must be 'joint,angle_deg,offset_nm'.")
    for n, r in rows[1:]:
        try:
            joint, angle, offset = int(r[0]), float(r[1]), float(r[2])
        except (ValueError, IndexError):
            raise ValueError(f"{path}:{n}: expected 'joint,angle_deg,offset_nm', got {r}.")
        if not 1 <= joint <= n_joints:
            raise ValueError(f"{path}:{n}: joint {joint} is outside 1..{n_joints}.")
        points.setdefault(joint - 1, []).append((angle, offset))
    if not points:
        raise ValueError(f"{path}: no table rows.")
    tables = {}
    for j, pts in points.items():
        pts.sort()
        try:
            tables[j] = AngleTable(tuple(a for a, _ in pts), tuple(o for _, o in pts), fade_deg)
        except ValueError as exc:
            raise ValueError(f"{path}: joint {j + 1}: {exc}")
    return tables
