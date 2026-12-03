#!/usr/bin/env python3
"""Staged verification on the Jetson Orin NX (or any Linux PC). Nothing here moves an arm.

  .venv/bin/python jetson/verify_jetson.py                                   # stages 1-3 (no hardware)
  .venv/bin/python jetson/verify_jetson.py --can can_left can_right --cams /dev/video0 /dev/video2 /dev/video4
  .venv/bin/python jetson/verify_jetson.py ... --host H --port P --api       # + one paid DreamZero call
Stages: 1 platform  2 python deps  3 offline tests (test_all, sdk_check)  4 CAN links  5 arms read-only
        6 cameras  7 server reachable  8 one DreamZero inference (--api only; uses credits)
Report: runs/jetson_check/report.json (+ camera snapshots). Exit 0 = no FAIL.
"""
import argparse
import json
import os
import platform
import socket
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
OUT = ROOT / "runs" / "jetson_check"
ROWS = []
# Piper X joint ranges, deg (PIPER_X_USER_MANUAL.pdf, "Joint Motion Range")
PIPER_X_LIMITS_DEG = [(-154, 154), (0, 195), (-175, 0), (-90, 90), (-90, 90), (-165, 165)]


def row(stage, name, status, detail=""):
    ROWS.append({"stage": stage, "check": name, "status": status, "detail": str(detail)[:400]})
    print(f"  {status:<4}  {name:<44} {str(detail)[:150]}", flush=True)


def sh(cmd, timeout=10):
    try:
        r = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout)
        return r.returncode, (r.stdout + r.stderr).strip()
    except subprocess.TimeoutExpired:
        return 124, "timeout"


def stage1():
    print("[1] platform")
    arch = platform.machine()
    tegra = Path("/etc/nv_tegra_release").read_text().split("\n")[0] if Path("/etc/nv_tegra_release").exists() else ""
    model = Path("/proc/device-tree/model").read_bytes().decode(errors="ignore").strip("\x00") \
        if Path("/proc/device-tree/model").exists() else platform.node()
    row(1, "architecture", "PASS" if arch == "aarch64" else "WARN", f"{arch} ({'Jetson' if tegra else 'not a Jetson'})")
    row(1, "board / L4T", "PASS" if tegra else "WARN", f"{model} | {tegra or 'no /etc/nv_tegra_release'}")
    v = sys.version_info
    row(1, "python", "PASS" if v >= (3, 8) else "FAIL", platform.python_version() + " (3.8 = JetPack 5, 3.10 = JetPack 6)")
    mem = {l.split(":")[0]: int(l.split()[1]) for l in Path("/proc/meminfo").read_text().splitlines() if l.split()}
    row(1, "RAM available", "PASS" if mem.get("MemAvailable", 0) > 1_000_000 else "WARN",
        f"{mem.get('MemAvailable', 0) / 1e6:.1f} GB of {mem.get('MemTotal', 0) / 1e6:.1f} GB")


def stage2():
    print("[2] python packages")
    for mod in ["numpy", "cv2", "msgpack", "websockets", "can", "pyAgxArm", "tqdm"]:
        try:
            m = __import__(mod)
            row(2, f"import {mod}", "PASS", getattr(m, "__version__", "ok"))
        except Exception as e:  # noqa: BLE001
            row(2, f"import {mod}", "FAIL", repr(e))
    try:
        import websockets.sync.client  # noqa: F401
        row(2, "websockets.sync.client", "PASS")
    except Exception as e:  # noqa: BLE001
        row(2, "websockets.sync.client", "FAIL", repr(e))
    try:
        from pyAgxArm import ArmModel
        row(2, "pyAgxArm has ArmModel.PIPER_X", "PASS" if hasattr(ArmModel, "PIPER_X") else "FAIL")
    except Exception as e:  # noqa: BLE001
        row(2, "pyAgxArm has ArmModel.PIPER_X", "FAIL", repr(e))


def stage3():
    print("[3] offline tests (fake server, fake arm, virtual CAN)")
    for script, t in (("test_all.py", 300), ("sdk_check.py", 90)):
        t0 = time.time()
        rc, out = sh(f'"{sys.executable}" "{ROOT / script}"', timeout=t)
        last = [l for l in out.splitlines() if "passed" in l]
        row(3, script, "PASS" if rc == 0 else "FAIL", f"{last[-1] if last else out[-300:]} ({time.time() - t0:.0f}s)")


def stage4(cans):
    print("[4] CAN links")
    gs = Path("/sys/module/gs_usb").exists()
    row(4, "gs_usb kernel module loaded", "PASS" if gs else "WARN", "USB-CAN adapters need it" if not gs else "")
    nets = [p.name for p in Path("/sys/class/net").iterdir() if (p / "type").read_text().strip() == "280"]
    row(4, "CAN interfaces present", "PASS" if nets else ("FAIL" if cans else "SKIP"), nets)
    for c in cans:
        rc, out = sh(f"ip -details -json link show dev {c}")
        if rc != 0:
            row(4, f"{c} exists", "FAIL", out)
            continue
        info = json.loads(out)[0]
        up = "UP" in info.get("flags", [])
        br = info.get("linkinfo", {}).get("info_data", {}).get("bittiming", {}).get("bitrate")
        row(4, f"{c} up", "PASS" if up else "FAIL", info.get("operstate"))
        row(4, f"{c} bitrate 1 Mbit/s", "PASS" if br == 1_000_000 else "FAIL", br)
        rc, out = sh(f"timeout 2 candump -n 50 {c} | wc -l", timeout=5)
        n = int(out.split()[-1]) if rc == 0 and out.split() and out.split()[-1].isdigit() else -1
        row(4, f"{c} traffic (candump 2 s)", "PASS" if n > 0 else ("WARN" if n < 0 else "FAIL"),
            f"{n} frames" if n >= 0 else "candump missing (apt install can-utils)")


def stage5(cans):
    print("[5] arms, read-only")
    import numpy as np
    import hw
    for c in cans:
        try:
            arm = hw.PiperX(channel=c)
            pose = arm.pose()
            row(5, f"{c} flange pose", "PASS", f"xyz {np.round(pose[:3], 4).tolist()} m rpy {np.round(np.rad2deg(pose[3:]), 1).tolist()} deg")
            time.sleep(1.0)
            ja = arm.r.get_joint_angles()
            if ja is None:
                row(5, f"{c} joint angles", "FAIL", "no joint feedback")
            else:
                deg = np.rad2deg(ja.msg)
                bad = [i + 1 for i, (d, (lo, hi)) in enumerate(zip(deg, PIPER_X_LIMITS_DEG)) if not lo - 3 <= d <= hi + 3]
                row(5, f"{c} joints inside Piper X ranges", "PASS" if not bad else "FAIL",
                    f"{np.round(deg, 1).tolist()} deg, {getattr(ja, 'hz', '?')} Hz" + (f", out of range: J{bad}" if bad else ""))
            fp = arm.r.get_flange_pose()
            hz = getattr(fp, "hz", None)
            row(5, f"{c} feedback rate", "PASS" if hz and hz > 20 else "WARN", f"flange pose {hz} Hz")
            w = arm.gripper_width()
            row(5, f"{c} gripper", "PASS" if w is not None else "WARN", f"{w * 1000:.1f} mm" if w is not None else "no gripper feedback")
            st = arm.r.get_arm_status()
            row(5, f"{c} arm status", "PASS" if st is not None else "WARN", st.msg if st is not None else "none")
        except Exception as e:  # noqa: BLE001
            row(5, f"{c} connect", "FAIL", repr(e))


def stage6(cams):
    print("[6] cameras")
    import cv2
    for d in cams:
        cap = cv2.VideoCapture(int(d) if d.isdigit() else d, cv2.CAP_V4L2)
        if not cap.isOpened():
            row(6, f"{d} opens", "FAIL", "cannot open (busy? permissions: groups | grep video)")
            continue
        ok, f, n, t0 = False, None, 0, time.time()
        while time.time() - t0 < 2.0:
            ok2, f2 = cap.read()
            if ok2:
                ok, f, n = True, f2, n + 1
        cap.release()
        if not ok:
            row(6, f"{d} frames", "FAIL", "opened but no frames (a depth/IR node? try the next /dev/video)")
            continue
        p = OUT / f"cam_{Path(d).name}.jpg"
        cv2.imwrite(str(p), f)
        colour = f.ndim == 3 and float(abs(f[..., 0].astype(int) - f[..., 2].astype(int)).mean()) > 1.0
        row(6, f"{d} frames", "PASS" if n / 2 >= 10 else "WARN", f"{f.shape[1]}x{f.shape[0]} {n / 2:.0f} fps -> {p.name}")
        row(6, f"{d} colour", "PASS" if colour else "WARN", "looks colour" if colour else "looks grey (IR/depth stream?)")


def stage7(host, port):
    print("[7] DreamZero server reachable")
    try:
        t0 = time.time()
        socket.create_connection((host, port), timeout=10).close()
        row(7, f"TCP {host}:{port}", "PASS", f"{(time.time() - t0) * 1000:.0f} ms")
    except Exception as e:  # noqa: BLE001
        row(7, f"TCP {host}:{port}", "FAIL", repr(e))
        return False
    try:
        from dz_client import DreamZeroClient
        cl = DreamZeroClient(host=host, port=port, connect_timeout_s=20)
        md = cl.metadata
        good = md.get("action_space") == "joint_position" and md.get("n_external_cameras") == 2 and md.get("needs_wrist_camera")
        row(7, "server metadata is DreamZero-DROID", "PASS" if good else "FAIL", md)
        cl.close()
        return good
    except Exception as e:  # noqa: BLE001
        row(7, "server metadata", "FAIL", repr(e))
        return False


def stage8(host, port):
    print("[8] one DreamZero inference (uses API credits)")
    import uuid
    import numpy as np
    from dz_client import DreamZeroClient
    from retarget import FRANKA_HOME
    cl = DreamZeroClient(host=host, port=port, connect_timeout_s=20)
    h, w = cl.metadata.get("image_resolution") or (180, 320)
    obs = {k: np.full((h, w, 3), 100, np.uint8) for k in
           ("observation/exterior_image_0_left", "observation/exterior_image_1_left", "observation/wrist_image_left")}
    obs.update({"observation/joint_position": FRANKA_HOME.astype(np.float32),
                "observation/cartesian_position": np.zeros(6, np.float32),
                "observation/gripper_position": np.zeros(1, np.float32),
                "prompt": "verification call", "session_id": str(uuid.uuid4())})
    try:
        t0 = time.time()
        a = cl.infer(obs)
        dt = time.time() - t0
        finite = bool(np.isfinite(a).all())
        row(8, "infer reply", "PASS" if finite and a.shape[1] == 8 else "FAIL",
            f"shape {a.shape}, {dt:.1f}s (first call includes warm-up), range [{a.min():.3f}, {a.max():.3f}]")
        row(8, "reset", "PASS", cl.reset({}))
    except Exception as e:  # noqa: BLE001
        row(8, "infer", "FAIL", repr(e))
    cl.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--can", nargs="*", default=[])
    ap.add_argument("--cams", nargs="*", default=[])
    ap.add_argument("--host")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--api", action="store_true", help="also run ONE inference (costs API credits)")
    ap.add_argument("--skip-tests", action="store_true", help="skip stage 3")
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    stage1(); stage2()
    if not a.skip_tests:
        stage3()
    stage4(a.can)
    if a.can:
        stage5(a.can)
    if a.cams:
        stage6(a.cams)
    if a.host:
        if stage7(a.host, a.port) and a.api:
            stage8(a.host, a.port)
    counts = {s: sum(r["status"] == s for r in ROWS) for s in ("PASS", "WARN", "FAIL", "SKIP")}
    rep = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "host": platform.node(), "args": vars(a), "counts": counts,
           "seconds": round(time.time() - t0, 1), "rows": ROWS}
    (OUT / "report.json").write_text(json.dumps(rep, indent=1, default=str))
    print(f"\n{counts}  in {rep['seconds']}s  -> {OUT / 'report.json'}")
    sys.stdout.flush()
    os._exit(1 if counts["FAIL"] else 0)   # os._exit: SDK reader threads must not keep the process alive


if __name__ == "__main__":
    main()
