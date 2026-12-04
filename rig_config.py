"""Shared rig calibration (piper_rig/, ~/piper_rig_data/calibration.json) -> run settings for a model controller.

Used by run_dream.py (DreamZero) and run_pi.py (pi0.5); the same file is in both repos. Rules:
- the calibration must pass `piper_rig/rig_calib.py check`; open MANUAL gates (axes, estop) are allowed only for
  watch-only runs (no motion), exactly like claude_piper's rig.json;
- an explicit command-line flag wins for devices and CAN, but CLAMPS only get stricter: z floor = max, speed = min,
  gripper opening = min;
- explicit --base-yaw-deg that disagrees with the calibration by > 1 deg is a warning (you may be testing a fix).
"""
import logging
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "piper_rig"))
import rig_calib as rc  # noqa: E402  (piper_rig/ is a plain folder, not a package)

DEFAULT_CALIB = rc.DEFAULT_CALIB
MANUAL_GATES = ("gate axes", "gate estop")


def load_checked(path, execute):
    """Load and check. Exit with the FAIL rows if it is not usable for this kind of run."""
    path = Path(path).expanduser()
    if not path.exists():
        sys.exit(f"calibration {path} not found: run piper_rig/CALIBRATION_RUNBOOK.md first, or drop --calib")
    cal = rc.load(path)
    bad = [t for st, t in rc.check(cal) if st == "FAIL"]
    manual = [t for t in bad if t.startswith(MANUAL_GATES)]
    if manual and not execute:
        for t in manual:
            logging.warning("calibration: %s (allowed for watch-only; required before --execute)", t)
        bad = [t for t in bad if t not in manual]
    if bad:
        sys.exit(f"calibration {path} has {len(bad)} FAIL rows (piper_rig/rig_calib.py check):\n  " + "\n  ".join(bad))
    return cal


def arm_settings(cal, arm):
    """Everything a controller needs for one arm, from the calibration."""
    flags = rc.to_dream(cal, arm)         # --can --ext0 --wrist --base-yaw-deg --gripper-max-mm --z-min-cm --speed-percent
    ext = cal["cameras"]["external"]
    other_eye = dict(ext["stream"], eye="right" if ext["stream"].get("eye", "left") == "left" else "left")
    return {"can": flags["--can"], "ext": flags["--ext0"], "wrist": flags["--wrist"],
            "ext_stream": dict(ext["stream"]), "ext_other_eye_stream": other_eye,
            "wrist_stream": dict(cal["cameras"][f"{arm}_wrist"]["stream"]),
            "base_yaw_deg": flags["--base-yaw-deg"], "gripper_max_mm": flags["--gripper-max-mm"],
            "z_min_cm": flags["--z-min-cm"], "speed_percent_max": flags["--speed-percent"]}


def merge(explicit, from_cal, default, kind, name):
    """kind: 'pick' (explicit > calibration > default), 'max' / 'min' (stricter of the given values)."""
    vals = [v for v in (explicit, from_cal) if v is not None]
    if kind == "pick":
        return vals[0] if vals else default
    if not vals:
        return default
    out = max(vals) if kind == "max" else min(vals)
    if explicit is not None and from_cal is not None and out != explicit:
        logging.warning("%s: %s from the command line is looser than the calibration; using %s", name, explicit, out)
    return out


def guard_for(cal, arms):
    from safety import WorldGuard
    s = cal["safety"]
    return WorldGuard({a: {"T_world_base": rc.T_world_base(cal, a), "box": cal["arms"][a]["box_world_m"],
                           "tcp_m": cal["arms"][a]["gripper"]["tcp_m"],
                           "approach_axis": cal["arms"][a]["gripper"]["approach_axis"]} for a in arms},
                      {"table_z": cal["table"]["z_m"], "pinch_min_above_table_m": s["pinch_min_above_table_m"],
                       "flange_min_above_table_m": s["flange_min_above_table_m"], "keep_apart_m": s["keep_apart_m"]})


def filled_example():
    """Test-only calibration: the template with claude_piper's example numbers (piper_rig selftests use the same)."""
    cal, _ = rc._filled_example()
    return cal


def _selftest():
    cal = filled_example()
    st = arm_settings(cal, "right")
    assert st["can"] == "can_right" and st["ext_other_eye_stream"]["eye"] == "right", st
    assert merge(3.0, 5.0, 5.0, "max", "z") == 5.0 and merge(None, None, 20, "min", "s") == 20
    assert merge("/dev/x", "/dev/y", None, "pick", "cam") == "/dev/x"
    g = guard_for(cal, ["left", "right"])
    assert set(g.arms) == {"left", "right"}
    print(f"rig_config selftest OK  right arm: {st}")


if __name__ == "__main__":
    _selftest()
