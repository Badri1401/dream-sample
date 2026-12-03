"""Fast checks (< 2 min, no GPU, no robot): kinematics, wire format, full loop against fake_server with planted failures."""
import json
import socket
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
PY = sys.executable
sys.path.insert(0, str(HERE))


def free_port():
    s = socket.socket(); s.bind(("127.0.0.1", 0)); p = s.getsockname()[1]; s.close(); return p


def run_case(name, server_flags, client_flags, expect_rc, check=None):
    port = free_port()
    srv = subprocess.Popen([PY, str(HERE / "fake_server.py"), "--port", str(port), *server_flags],
                           stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    time.sleep(1.0)
    t0 = time.time()
    cl = subprocess.run([PY, str(HERE / "run_dream.py"), "--port", str(port), "--run", f"test_{name}",
                         "--connect-timeout-s", "10", *client_flags], capture_output=True, text=True, timeout=120)
    srv.terminate(); srv.wait(5)
    ok = (cl.returncode == 0) == (expect_rc == 0)
    summ_p = HERE / "runs" / f"test_{name}" / "summary.json"
    summ = json.loads(summ_p.read_text()) if summ_p.exists() else {}
    if ok and check:
        ok = check(summ, cl.stderr)
    print(f"{'PASS' if ok else 'FAIL'}  {name:<18} rc={cl.returncode} {time.time() - t0:4.1f}s  "
          f"stop={summ.get('stop_reason')} chunks={summ.get('chunks')} clamped={summ.get('steps_clamped')}")
    if not ok:
        print(cl.stderr[-2500:])
    return ok


def main():
    from dz_client import packb, unpackb
    import retarget
    retarget._selftest()
    x = {"a": np.arange(12, dtype=np.float32).reshape(3, 4), "s": "hi", "n": np.float64(2.5)}
    y = unpackb(packb(x))
    assert np.array_equal(y["a"], x["a"]) and y["s"] == "hi" and y["n"] == 2.5
    print("PASS  msgpack-numpy roundtrip")
    results = [
        run_case("video_watch", [], ["--source", "video", "--chunks", "3"], 0,
                 lambda s, e: s["chunks"] == 3 and s["stop_reason"] == "done" and "server reset: reset successful" in e),
        run_case("fake_execute", [], ["--source", "synthetic", "--robot", "fake", "--execute", "--no-confirm",
                                      "--chunks", "3", "--realtime", "no"], 0,
                 lambda s, e: s["executed"] and s["chunks"] == 3),
        run_case("slow_server", ["--delay-s", "1.5"], ["--source", "synthetic", "--chunks", "2"], 0,
                 lambda s, e: s["latency_s"]["all"][0] >= 1.4),
        run_case("dropped_conn", ["--drop-after", "1"], ["--source", "synthetic", "--chunks", "3"], 0,
                 lambda s, e: s["chunks"] == 3 and "reconnecting once" in e),
        run_case("server_error", ["--error-at", "2"], ["--source", "synthetic", "--chunks", "3"], 1,
                 lambda s, e: s["chunks"] == 1 and "planted failure" in e),
        run_case("bad_shape", ["--bad-shape-at", "2"], ["--source", "synthetic", "--chunks", "3"], 1,
                 lambda s, e: s["chunks"] == 1 and "unexpected action reply" in e),
        run_case("no_server", [], ["--source", "synthetic", "--chunks", "1", "--host", "127.0.0.1",
                                   "--port", "1"], 1, None),
    ]
    # corrupt video file must fail loudly before any inference
    bad = HERE / "runs" / "corrupt.mp4"; bad.parent.mkdir(exist_ok=True); bad.write_bytes(b"\x00garbage" * 100)
    results.append(run_case("corrupt_video", [], ["--source", "video", "--ext0", str(bad), "--chunks", "1"], 1,
                            None))
    print(f"\n{sum(results)}/{len(results)} loop cases passed")
    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
