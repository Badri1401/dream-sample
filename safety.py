"""World-frame safety guard built from the shared rig calibration (piper_rig/calibration.json). Pure numpy.

Same rules as claude_piper/rig.py `violations` (the Claude controller), applied to every target a model produces:
- the PINCH point (flange + tcp_m along the approach axis) stays inside the arm's `box_world_m`: clamped into it;
- pinch >= table + pinch_min_above_table_m and flange >= table + flange_min_above_table_m: target lifted;
- the two grippers (flange->pinch segments) stay >= keep_apart_m apart: otherwise the arm HOLDS its last target.
If a target cannot be fixed by clamping (lifting pushes it out of the box), the arm also holds.
Clamping is a projection, so a target path that leaves the box slides along its wall: no jumps.
This sits AFTER retarget.py's own clamps (start-pose box, z floor, step limit), so both limits apply.
"""
import threading

import numpy as np

AX = {"x": 0, "y": 1, "z": 2}


def rpy_to_R(r, p, y):
    """R = Rz(y) Ry(p) Rx(r) (pyAgxArm convention; same as retarget.rpy_to_R and piper_rig/rig_calib.rpy_to_R)."""
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_vec(R, name):
    """'z' / '-z' / '+x' ... -> that column of R (signed)."""
    s = -1.0 if name.startswith("-") else 1.0
    return s * R[:, AX[name.lstrip("+-")]]


def seg_dist(p0, p1, q0, q1):
    """Shortest distance between segments p0-p1 and q0-q1."""
    d1, d2, r = p1 - p0, q1 - q0, p0 - q0
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    if a < 1e-12 and e < 1e-12:
        return float(np.linalg.norm(r))
    if a < 1e-12:
        s, t = 0.0, np.clip(f / e, 0, 1)
    else:
        c = d1 @ r
        if e < 1e-12:
            s, t = np.clip(-c / a, 0, 1), 0.0
        else:
            b = d1 @ d2
            den = a * e - b * b
            s = np.clip((b * f - c * e) / den, 0, 1) if den > 1e-12 else 0.0
            t = (b * s + f) / e
            if t < 0:
                s, t = np.clip(-c / a, 0, 1), 0.0
            elif t > 1:
                s, t = np.clip((b - c) / a, 0, 1), 1.0
    return float(np.linalg.norm((p0 + d1 * s) - (q0 + d2 * t)))


class WorldGuard:
    """arms: {name: {"T_world_base": 4x4, "box": [[x0,x1],[y0,y1],[z0,z1]], "tcp_m": float, "approach_axis": "z"}}
    limits: {"table_z", "pinch_min_above_table_m", "flange_min_above_table_m", "keep_apart_m"}.
    Thread-safe: the two arm loops of a bimanual run share one guard (keep-apart needs both arms' targets)."""

    def __init__(self, arms, limits):
        self.arms = {k: dict(v, T_world_base=np.asarray(v["T_world_base"], float), box=np.asarray(v["box"], float))
                     for k, v in arms.items()}
        self.lim = dict(limits)
        self.lock = threading.Lock()
        self.current = {}                      # arm -> (flange_w, pinch_w) of its last accepted target
        self.counts = {k: {} for k in arms}

    def segment(self, arm, pose):
        """pyAgxArm flange pose (base frame) -> (flange_w, pinch_w)."""
        A = self.arms[arm]
        Tb = A["T_world_base"]
        R = Tb[:3, :3] @ rpy_to_R(*pose[3:6])
        f = Tb[:3, :3] @ np.asarray(pose[:3], float) + Tb[:3, 3]
        return f, f + A["tcp_m"] * axis_vec(R, A["approach_axis"])

    def violations(self, arm, pose):
        """Text list of broken limits for this pose (no fixing). Used for the start-pose check."""
        A, L = self.arms[arm], self.lim
        f, p = self.segment(arm, pose)
        out = []
        lo, hi = A["box"][:, 0], A["box"][:, 1]
        if np.any(p < lo - 1e-9) or np.any(p > hi + 1e-9):
            out.append(f"pinch {np.round(p, 3).tolist()} outside {arm} box {A['box'].tolist()}")
        if p[2] < L["table_z"] + L["pinch_min_above_table_m"] - 1e-9:
            out.append(f"pinch z {p[2]:.3f} below table + {L['pinch_min_above_table_m']}")
        if f[2] < L["table_z"] + L["flange_min_above_table_m"] - 1e-9:
            out.append(f"flange z {f[2]:.3f} below table + {L['flange_min_above_table_m']}")
        with self.lock:
            other = {k: v for k, v in self.current.items() if k != arm}
        for k, (of, op) in other.items():
            gap = seg_dist(f, p, of, op)
            if gap < L["keep_apart_m"]:
                out.append(f"{gap:.3f} m from the {k} gripper (< keep_apart {L['keep_apart_m']})")
        return out

    def _count(self, arm, why):
        self.counts[arm][why] = self.counts[arm].get(why, 0) + 1

    def commit(self, arm, pose):
        with self.lock:
            self.current[arm] = self.segment(arm, pose)

    def filter(self, arm, pose, prev_pose):
        """-> (pose to send, list of reasons). prev_pose = the last pose sent/planned for this arm (already safe)."""
        A, L = self.arms[arm], self.lim
        pose = np.asarray(pose, float).copy()
        f, p = self.segment(arm, pose)
        why = []
        lo, hi = A["box"][:, 0], A["box"][:, 1]
        pc = np.clip(p, lo, hi)
        if not np.allclose(pc, p):
            why.append("world_box")
        lift = max(0.0, L["table_z"] + L["pinch_min_above_table_m"] - pc[2],
                   L["table_z"] + L["flange_min_above_table_m"] - (f[2] + pc[2] - p[2]))
        if lift > 0:
            why.append("table")
        shift = pc - p + np.array([0, 0, lift])
        f2, p2 = f + shift, p + shift
        hold = None
        if np.any(p2 < lo - 1e-9) or np.any(p2 > hi + 1e-9):
            hold = "hold_box_vs_table"            # lifting pushed it out of the box: box too low for this tool
        with self.lock:
            other = {k: v for k, v in self.current.items() if k != arm}
        for k, (of, op) in other.items():
            if seg_dist(f2, p2, of, op) < L["keep_apart_m"]:
                hold = f"hold_keep_apart_{k}"
        if hold:
            why.append(hold)
            for w in why:
                self._count(arm, w)
            out = np.asarray(prev_pose, float).copy()
            self.commit(arm, out)
            return out, why
        if why:
            Tb = A["T_world_base"]
            pose[:3] = Tb[:3, :3].T @ (f2 - Tb[:3, 3])
            for w in why:
                self._count(arm, w)
        self.commit(arm, pose)
        return pose, why


def _selftest():
    T = np.eye(4); T[:3, 3] = [0, 0.3, 0]
    Tr = np.eye(4); Tr[:3, 3] = [0, -0.3, 0]
    lim = {"table_z": 0.0, "pinch_min_above_table_m": 0.005, "flange_min_above_table_m": 0.05, "keep_apart_m": 0.15}
    g = WorldGuard({"left": {"T_world_base": T, "box": [[0.1, 0.5], [-0.05, 0.6], [0.0, 0.4]], "tcp_m": 0.13,
                             "approach_axis": "z"},
                    "right": {"T_world_base": Tr, "box": [[0.1, 0.5], [-0.6, 0.05], [0.0, 0.4]], "tcp_m": 0.13,
                              "approach_axis": "z"}}, lim)
    down = [0.0, np.pi, 0.0]                 # roll pi: tool z points down
    p0 = np.array([0.3, 0.0, 0.25, *down])   # left base frame -> world (0.3, 0.3, 0.25), pinch z 0.12
    f, p = g.segment("left", p0)
    assert np.allclose(f, [0.3, 0.3, 0.25]) and np.allclose(p, [0.3, 0.3, 0.12]), (f, p)
    out, why = g.filter("left", p0, p0)
    assert not why and np.allclose(out, p0)
    out, why = g.filter("left", [0.7, 0.0, 0.25, *down], p0)            # x beyond box -> clamped to 0.5
    assert why == ["world_box"] and abs(out[0] - 0.5) < 1e-9, (out, why)
    out, why = g.filter("left", [0.3, 0.0, 0.10, *down], p0)            # pinch below table -> lifted
    assert "table" in why and abs(g.segment("left", out)[1][2] - 0.005) < 1e-9 and abs(out[2] - 0.135) < 1e-9, (out, why)
    g.commit("left", [0.3, -0.3, 0.25, *down])  # left gripper at world y 0.0 (inside its box, y >= -0.05)
    near = np.array([0.3, 0.33, 0.25, *down])   # right gripper at world y 0.03 (inside its box): 3 cm apart
    out, why = g.filter("right", near, [0.3, 0.0, 0.25, *down])
    assert why and why[-1] == "hold_keep_apart_left" and np.allclose(out[:3], [0.3, 0.0, 0.25]), (out, why)
    assert g.violations("right", near), "violations() must flag keep-apart"
    assert abs(seg_dist(np.zeros(3), np.array([1.0, 0, 0]), np.array([0.5, 1, 0]), np.array([0.5, 2, 0])) - 1) < 1e-12
    print("safety selftest OK  (box clamp, table lift, keep-apart hold, segment distance)")


if __name__ == "__main__":
    _selftest()
