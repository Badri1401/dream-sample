"""Franka (DROID) joint actions -> Piper X flange targets.

DreamZero-DROID outputs absolute Franka Panda joint positions. Piper X has 6 joints and other link lengths, so joint
angles cannot be copied. We run a *virtual Franka*: Franka FK turns each predicted joint vector into a hand pose, and the
hand's motion relative to the session's first pose is replayed on the Piper flange, relative to the Piper's own start
pose, expressed in a shared world frame (x forward, y left, z up), scaled, and clamped to a box.

Franka FK: Craig (modified) DH parameters from Franka's robot docs (frankaemika.github.io/docs/control_parameters.html);
flange 0.107 m after joint 7. Self-check: q = 0 puts the flange at (0.088, 0, 0.926) m.
Piper pose convention (pyAgxArm docs/piper/piper_api.md): [x, y, z, roll, pitch, yaw], m and rad,
R = Rz(yaw) Ry(pitch) Rx(roll); move_p range: pitch in [-pi/2, pi/2].
"""
from dataclasses import dataclass, field

import numpy as np

# (a, d, alpha) per joint, modified DH, Franka Panda / FR3
_DH = [(0.0, 0.333, 0.0), (0.0, 0.0, -np.pi / 2), (0.0, 0.316, np.pi / 2), (0.0825, 0.0, np.pi / 2),
       (-0.0825, 0.384, -np.pi / 2), (0.0, 0.0, np.pi / 2), (0.088, 0.0, np.pi / 2)]
_FLANGE_D = 0.107
# DROID-style reset pose (rad); used as the virtual Franka start when no real Franka exists
FRANKA_HOME = np.array([0.0, -np.pi / 5, 0.0, -4 * np.pi / 5, 0.0, 3 * np.pi / 5, 0.0])
FRANKA_LIMITS = np.array([[-2.8973, 2.8973], [-1.7628, 1.7628], [-2.8973, 2.8973], [-3.0718, -0.0698],
                          [-2.8973, 2.8973], [-0.0175, 3.7525], [-2.8973, 2.8973]])


def _mdh(a, d, alpha, theta):
    ca, sa, ct, st = np.cos(alpha), np.sin(alpha), np.cos(theta), np.sin(theta)
    return np.array([[ct, -st, 0, a], [st * ca, ct * ca, -sa, -d * sa], [st * sa, ct * sa, ca, d * ca], [0, 0, 0, 1.0]])


def franka_fk(q):
    """4x4 base->flange transform for 7 joint angles (rad)."""
    T = np.eye(4)
    for (a, d, al), th in zip(_DH, q):
        T = T @ _mdh(a, d, al, th)
    return T @ _mdh(0.0, _FLANGE_D, 0.0, 0.0)


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def R_to_rpy(R):
    p = np.arcsin(np.clip(-R[2, 0], -1.0, 1.0))
    if abs(np.cos(p)) < 1e-6:  # gimbal lock: put everything in yaw
        return np.array([0.0, p, np.arctan2(-R[0, 1], R[1, 1])])
    return np.array([np.arctan2(R[2, 1], R[2, 2]), p, np.arctan2(R[1, 0], R[0, 0])])


def _rotvec(R):
    ang = np.arccos(np.clip((np.trace(R) - 1) / 2, -1.0, 1.0))
    if ang < 1e-9:
        return np.zeros(3)
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(ang))
    return axis * ang


def _from_rotvec(v):
    ang = np.linalg.norm(v)
    if ang < 1e-12:
        return np.eye(3)
    k = v / ang
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


@dataclass
class RetargetCfg:
    scale: float = 0.7              # Franka reach 0.855 m vs Piper X working radius 0.67 m (manual)
    box_m: float = 0.12             # max |offset| per axis from the Piper start pose
    z_min_m: float = 0.05           # never below this height in the Piper base frame
    max_step_m: float = 0.01        # max translation between consecutive targets
    max_rot_rad: float = np.deg2rad(30)   # max rotation away from start orientation
    use_rotation: bool = True
    base_yaw_rad: float = 0.0       # Piper base yaw relative to the virtual Franka base (mounting)
    gripper_max_m: float = 0.07     # Piper gripper width at DROID gripper = 0 (open)
    gripper_closed_is_one: bool = True   # DROID convention: 1 = closed
    franka_limits: np.ndarray = field(default_factory=lambda: FRANKA_LIMITS.copy())


class Retargeter:
    def __init__(self, cfg: RetargetCfg, franka_q0, piper_pose0):
        self.cfg = cfg
        self.Tf0 = franka_fk(franka_q0)
        self.p0 = np.asarray(piper_pose0[:3], float)
        self.R0 = rpy_to_R(*piper_pose0[3:6])
        c, s = np.cos(cfg.base_yaw_rad), np.sin(cfg.base_yaw_rad)
        self.Ralign = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        self.last = np.asarray(piper_pose0[:3], float)
        self.clamp_count = 0

    def gripper_width(self, g):
        g = float(np.clip(g, 0.0, 1.0))
        open_frac = 1.0 - g if self.cfg.gripper_closed_is_one else g
        return open_frac * self.cfg.gripper_max_m

    def target(self, franka_q):
        """Return (piper_pose[6], info) for one predicted Franka joint vector."""
        cfg, clamped = self.cfg, []
        q = np.clip(franka_q, cfg.franka_limits[:, 0], cfg.franka_limits[:, 1])
        if not np.allclose(q, franka_q):
            clamped.append("franka_limits")
        Tf = franka_fk(q)
        dp = self.Ralign @ (Tf[:3, 3] - self.Tf0[:3, 3]) * cfg.scale
        dp_c = np.clip(dp, -cfg.box_m, cfg.box_m)
        if not np.allclose(dp, dp_c):
            clamped.append("box")
        p = self.p0 + dp_c
        if p[2] < cfg.z_min_m:
            p[2] = cfg.z_min_m
            clamped.append("z_min")
        step = p - self.last
        n = np.linalg.norm(step)
        if n > cfg.max_step_m:
            p = self.last + step * (cfg.max_step_m / n)
            clamped.append("step")
        self.last = p.copy()
        R = self.R0
        if cfg.use_rotation:  # world-frame rotation delta: independent of each tool's axis convention
            dR = self.Ralign @ (Tf[:3, :3] @ self.Tf0[:3, :3].T) @ self.Ralign.T
            v = _rotvec(dR)
            if np.linalg.norm(v) > cfg.max_rot_rad:
                v = v * (cfg.max_rot_rad / np.linalg.norm(v))
                clamped.append("rot")
            R = _from_rotvec(v) @ self.R0
        rpy = R_to_rpy(R)
        if abs(rpy[1]) > np.pi / 2 + 1e-9:   # SDK range is the closed interval [-pi/2, pi/2]
            rpy[1] = np.sign(rpy[1]) * np.pi / 2
            clamped.append("pitch")
        self.clamp_count += bool(clamped)
        return np.concatenate([p, rpy]), {"clamped": clamped, "dp_raw": dp.tolist()}


def _selftest():
    T = franka_fk(np.zeros(7))
    assert np.allclose(T[:3, 3], [0.088, 0.0, 0.926], atol=1e-9), T[:3, 3]
    Th = franka_fk(FRANKA_HOME)
    assert 0.3 < Th[0, 3] < 0.6 and abs(Th[1, 3]) < 1e-9 and 0.3 < Th[2, 3] < 0.7, Th[:3, 3]
    for rpy in ([0.1, -0.4, 2.0], [3.0, 1.2, -2.5], [-0.3, 0.0, 0.0]):
        assert np.allclose(R_to_rpy(rpy_to_R(*rpy)), rpy, atol=1e-9)
    rt = Retargeter(RetargetCfg(), FRANKA_HOME, [0.25, 0.0, 0.25, 0.0, np.pi / 2, 0.0])
    pose, info = rt.target(FRANKA_HOME)
    assert np.allclose(pose[:3], [0.25, 0, 0.25]) and not info["clamped"], (pose, info)
    q = FRANKA_HOME.copy(); q[0] += 0.3   # yaw the Franka base joint: hand moves +y
    for _ in range(40):
        pose, info = rt.target(q)
    assert pose[1] > 0.0 and abs(pose[1]) <= 0.12 + 1e-9 and np.linalg.norm(pose[:3] - [0.25, 0, 0.25]) < 0.2, pose
    assert rt.gripper_width(0.0) == 0.07 and rt.gripper_width(1.0) == 0.0
    print(f"retarget selftest OK  home flange={np.round(Th[:3, 3], 3).tolist()}  j1+0.3 -> piper {np.round(pose, 3).tolist()}")


if __name__ == "__main__":
    _selftest()
