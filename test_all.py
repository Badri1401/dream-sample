"""Fast checks (< 2 min, no GPU, no robot): kinematics, wire format, safety guard, stereo crop, calibration, and the
full loop against fake_server with planted failures (one arm, both arms, async)."""
import json
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
PY = sys.executable
RUNS = HERE / "runs"
sys.path.insert(0, str(HERE))


def free_port():
    s = socket.socket(); s.bind(("127.0.0.1", 0)); p = s.getsockname()[1]; s.close(); return p


def run_case(name, server_flags, client_flags, expect_rc, check=None, n_servers=1):
    """server_flags: list of flags (one server) or list of lists (one per server). {p0} {p1} in client_flags = ports."""
    flags = server_flags if server_flags and isinstance(server_flags[0], list) else [server_flags] * n_servers
    shutil.rmtree(RUNS / f"test_{name}", ignore_errors=True)   # steps.jsonl is appended to
    ports = [free_port() for _ in flags]
    srvs = [subprocess.Popen([PY, str(HERE / "fake_server.py"), "--port", str(p), *f],
                             stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True) for p, f in zip(ports, flags)]
    time.sleep(1.0)
    t0 = time.time()
    cf = [c.format(p0=ports[0], p1=ports[-1]) for c in client_flags]
    cl = subprocess.run([PY, str(HERE / "run_dream.py"), "--port", str(ports[0]), "--run", f"test_{name}",
                         "--connect-timeout-s", "10", *cf], capture_output=True, text=True, timeout=120)
    for s in srvs:
        s.terminate(); s.wait(5)
    ok = (cl.returncode == 0) == (expect_rc == 0)
    summ_p = RUNS / f"test_{name}" / "summary.json"
    summ = json.loads(summ_p.read_text()) if summ_p.exists() else {}
    if ok and check:
        try:
            ok = bool(check(summ, cl.stderr))
        except Exception as e:  # noqa: BLE001
            print(f"  check raised {e!r}")
            ok = False
    print(f"{'PASS' if ok else 'FAIL'}  {name:<22} rc={cl.returncode} {time.time() - t0:4.1f}s  "
          f"stop={str(summ.get('stop_reason'))[:70]} chunks={summ.get('chunks')}")
    if not ok:
        print(cl.stderr[-2500:])
    return ok


def write_calib(name, edit=None):
    import rig_config
    cal = rig_config.filled_example()
    if edit:
        edit(cal)
    p = RUNS / f"{name}.json"
    p.write_text(json.dumps(cal, indent=1))
    return str(p)


def steps(name, arm=None):
    p = RUNS / f"test_{name}" / (f"{arm}/steps.jsonl" if arm else "steps.jsonl")
    return [json.loads(l) for l in p.read_text().splitlines()]


def unit_tests():
    from dz_client import packb, unpackb
    import hw
    import loop
    import retarget
    import rig_config
    import safety
    retarget._selftest(); safety._selftest(); loop._selftest(); rig_config._selftest()
    x = {"a": np.arange(12, dtype=np.float32).reshape(3, 4), "s": "hi", "n": np.float64(2.5)}
    y = unpackb(packb(x))
    assert np.array_equal(y["a"], x["a"]) and y["s"] == "hi" and y["n"] == 2.5
    print("PASS  msgpack-numpy roundtrip")
    # stereo crop: a side-by-side recording (left eye red, right eye blue), 640x200 = ratio 3.2 like the ORB 3840x1200
    sbs = RUNS / "sbs.mp4"
    vw = cv2.VideoWriter(str(sbs), cv2.VideoWriter_fourcc(*"mp4v"), 15, (640, 200))
    for _ in range(10):
        f = np.zeros((200, 640, 3), np.uint8); f[:, :320] = (0, 0, 255); f[:, 320:] = (255, 0, 0)   # BGR
        vw.write(f)
    vw.release()
    st = {"width": 640, "height": 200, "layout": "side_by_side", "eye": "left"}
    v = hw.VideoFiles({"L": str(sbs), "R": str(sbs)}, streams={"L": st, "R": dict(st, eye="right")})
    l, r = v.read("L"), v.read("R")
    assert l.shape == (200, 320, 3) and l[..., 0].mean() > 200 and l[..., 2].mean() < 50, "left eye must be red (RGB)"
    assert r.shape == (200, 320, 3) and r[..., 2].mean() > 200, "right eye must be blue"
    try:
        hw.crop_stereo(np.zeros((480, 640, 3), np.uint8), st, "mono")
        raise AssertionError("a 640x480 frame must be refused when the calibration says side_by_side")
    except RuntimeError as e:
        assert "not a side-by-side" in str(e)
    assert hw.crop_stereo(np.zeros((480, 640, 3)), None).shape == (480, 640, 3)
    print("PASS  stereo eye crop (left/right eye, mono frame refused, no stream = passthrough)")


def main():
    RUNS.mkdir(exist_ok=True)
    unit_tests()
    syn = ["--source", "synthetic"]
    good = write_calib("test_calib")
    gates_open = write_calib("test_calib_gates", lambda c: c["gates"]["axes"].update(passed=None))
    # right arm start (fake arm): flange (0.25, 0, 0.25) rpy (0, pi/2, 0) in its base at world y -0.3; approach z ->
    # pinch at world (0.38, -0.3, 0.25). A 1 cm box around it makes the guard clamp the drifting fake actions.
    tight = write_calib("test_calib_tight", lambda c: c["arms"]["right"].update(
        box_world_m=[[0.375, 0.385], [-0.305, -0.295], [0.245, 0.255]]))
    results = [
        run_case("video_watch", [], ["--source", "video", "--chunks", "3"], 0,
                 lambda s, e: s["chunks"] == 3 and s["stop_reason"] == "done" and "server reset: reset successful" in e),
        run_case("fake_execute", [], [*syn, "--robot", "fake", "--execute", "--no-confirm",
                                      "--chunks", "3", "--realtime", "no"], 0,
                 lambda s, e: s["executed"] and s["chunks"] == 3),
        run_case("slow_server", ["--delay-s", "1.5"], [*syn, "--chunks", "2"], 0,
                 lambda s, e: s["latency_s"]["all"][0] >= 1.4),
        run_case("dropped_conn", ["--drop-after", "1"], [*syn, "--chunks", "3"], 0,
                 lambda s, e: s["chunks"] == 3 and "reconnecting once" in e),
        run_case("server_error", ["--error-at", "2"], [*syn, "--chunks", "3"], 1,
                 lambda s, e: s["chunks"] == 1 and "planted failure" in e),
        run_case("bad_shape", ["--bad-shape-at", "2"], [*syn, "--chunks", "3"], 1,
                 lambda s, e: s["chunks"] == 1 and "unexpected action reply" in e),
        run_case("no_server", [], [*syn, "--chunks", "1", "--host", "127.0.0.1", "--port", "1"], 1, None),
        # ---- calibration
        run_case("calib_watch", [], [*syn, "--calib", good, "--arm", "right", "--robot", "fake", "--chunks", "2",
                                     "--realtime", "no"], 0,
                 lambda s, e: s["calibration"] == good and s["guard"] == {} and "can_right" in e),
        run_case("calib_template", [], [*syn, "--calib", str(HERE / "piper_rig/calibration.example.json"),
                                        "--chunks", "1"], 1, lambda s, e: "FAIL rows" in e),
        run_case("calib_gates_watch", [], [*syn, "--calib", gates_open, "--chunks", "1", "--realtime", "no"], 0,
                 lambda s, e: "allowed for watch-only" in e),
        run_case("calib_gates_execute", [], [*syn, "--calib", gates_open, "--robot", "fake", "--execute",
                                             "--no-confirm", "--chunks", "1"], 1, lambda s, e: "gate axes" in e),
        run_case("calib_guard_clamps", [], [*syn, "--calib", tight, "--arm", "right", "--robot", "fake", "--execute",
                                            "--no-confirm", "--chunks", "3", "--realtime", "no"], 0,
                 lambda s, e: s["guard"].get("world_box", 0) > 10 and guard_inside("calib_guard_clamps", tight)),
        # ---- both arms (two servers)
        run_case("both_arms", [], [*syn, "--calib", good, "--arm", "both", "--server-left", "127.0.0.1:{p0}",
                                   "--server-right", "127.0.0.1:{p1}", "--robot", "fake", "--execute", "--no-confirm",
                                   "--chunks", "3", "--realtime", "no"], 0,
                 lambda s, e: s["arms"]["left"]["chunks"] == 3 and s["arms"]["right"]["chunks"] == 3
                 and len(steps("both_arms", "left")) == 72 and len(steps("both_arms", "right")) == 72
                 and "left server reset" in e and "right server reset" in e, n_servers=2),
        run_case("both_one_server", [], [*syn, "--calib", good, "--arm", "both", "--server-left", "127.0.0.1:{p0}",
                                         "--server-right", "127.0.0.1:{p0}", "--chunks", "1"], 1,
                 lambda s, e: "two DIFFERENT servers" in e),
        run_case("both_right_fails", [[], ["--error-at", "2"]],
                 [*syn, "--calib", good, "--arm", "both", "--server-left", "127.0.0.1:{p0}", "--server-right",
                  "127.0.0.1:{p1}", "--chunks", "4", "--realtime", "yes", "--hz", "100", "--slowdown", "1"], 1,
                 lambda s, e: "planted failure" in s["arms"]["right"]["stop_reason"]
                 and s["arms"]["left"]["stop_reason"].startswith("stopped") and s["arms"]["left"]["chunks"] < 4),
        # ---- async. 0.15 s model at 60 Hz playback (dt 17 ms) = ~9 steps latency < half a chunk (12): the next chunk
        # is requested ~11 steps early, spliced ~9 steps late, the arm never starves, the 1 cm step limit holds.
        run_case("async_execute", ["--delay-s", "0.15"], [*syn, "--robot", "fake", "--execute", "--no-confirm",
                                                          "--async", "--chunks", "5", "--hz", "60", "--slowdown", "1"], 0,
                 lambda s, e: s["chunks"] == 5 and len(s["async"]["splice_delays"]) == 4
                 and all(5 <= d <= 14 for d in s["async"]["splice_delays"]) and s["steps"] < 5 * 24
                 and s["async"]["starved_steps"] <= 3 and max_jump("async_execute") <= 0.0101
                 and "slower than half a chunk" not in e),
        # 0.3 s model = ~18 steps > half a chunk: must warn (the arm starves; README explains the --slowdown fix)
        run_case("async_slow_warns", ["--delay-s", "0.3"], [*syn, "--async", "--chunks", "3", "--hz", "60",
                                                            "--slowdown", "1"], 0,
                 lambda s, e: "slower than half a chunk" in e and s["async"]["starved_steps"] > 0),
        run_case("async_needs_noconfirm", [], [*syn, "--robot", "fake", "--execute", "--async", "--chunks", "1"], 1,
                 lambda s, e: "needs --no-confirm" in e),
    ]
    bad = RUNS / "corrupt.mp4"; bad.write_bytes(b"\x00garbage" * 100)
    results.append(run_case("corrupt_video", [], ["--source", "video", "--ext0", str(bad), "--chunks", "1"], 1, None))
    print(f"\n{sum(results)}/{len(results)} loop cases passed")
    sys.exit(0 if all(results) else 1)


def guard_inside(name, calib):
    """Every sent target's pinch point is inside the (tight) calibrated box."""
    import rig_config
    cal = json.loads(Path(calib).read_text())
    g = rig_config.guard_for(cal, ["right"])
    box = np.asarray(cal["arms"]["right"]["box_world_m"])
    for r in steps(name):
        _, p = g.segment("right", r["piper_target"])
        if np.any(p < box[:, 0] - 1e-4) or np.any(p > box[:, 1] + 1e-4):   # targets are logged rounded to 1e-5
            return False
    return True


def max_jump(name):
    """Largest flange translation between consecutive sent targets (the 1 cm step limit must hold across splices)."""
    t = np.array([r["piper_target"][:3] for r in steps(name)])
    return float(np.linalg.norm(np.diff(t, axis=0), axis=1).max())


if __name__ == "__main__":
    main()
