"""Local stand-in for the DreamZero server (same wire protocol, no GPU), with planted failures for tests.

  python fake_server.py --port 8765                      # well-behaved
  python fake_server.py --port 8765 --delay-s 2          # slow model
  python fake_server.py --port 8765 --drop-after 2       # close the socket during the 3rd infer
  python fake_server.py --port 8765 --error-at 3         # reply with an error string on the 3rd infer
  python fake_server.py --port 8765 --bad-shape-at 2     # reply (24, 7) on the 2nd infer
Actions: start from the sent joint state, drift joint 1 and joint 4 slowly, gripper closes over the 2nd chunk.
"""
import argparse
import logging
import time

import numpy as np
from websockets.sync.server import serve

from dz_client import packb, unpackb

META = {"image_resolution": (180, 320), "n_external_cameras": 2, "needs_wrist_camera": True,
        "needs_stereo_camera": False, "needs_session_id": True, "action_space": "joint_position"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--delay-s", type=float, default=0.0)
    ap.add_argument("--drop-after", type=int, default=0)
    ap.add_argument("--error-at", type=int, default=0)
    ap.add_argument("--bad-shape-at", type=int, default=0)
    ap.add_argument("--horizon", type=int, default=24)
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s fake_server %(message)s")
    state = {"n": 0, "dropped": False}

    def handler(ws):
        ws.send(packb(META))
        for msg in ws:
            obs = unpackb(msg)
            if obs.get("endpoint") == "reset":
                logging.info("reset (a real server saves its dream video here)")
                ws.send("reset successful")  # same text as upstream eval_utils/policy_server.py:99
                continue
            state["n"] += 1
            n = state["n"]
            shapes = {k: getattr(v, "shape", None) for k, v in obs.items() if hasattr(v, "shape")}
            logging.info("infer #%d session=%s prompt=%r shapes=%s", n, obs.get("session_id"), obs.get("prompt"), shapes)
            for k in ("observation/exterior_image_0_left", "observation/exterior_image_1_left", "observation/wrist_image_left"):
                img = obs[k]
                assert img.dtype == np.uint8 and img.shape[-3:] == (180, 320, 3), (k, img.shape, img.dtype)
            if a.drop_after and n == a.drop_after + 1 and not state["dropped"]:
                state["dropped"] = True
                logging.info("planted failure: dropping connection")
                ws.close()
                return
            if a.error_at and n == a.error_at:
                ws.send("planted failure: CUDA out of memory (fake)")
                continue
            time.sleep(a.delay_s)
            q = np.asarray(obs["observation/joint_position"], np.float64).reshape(-1)
            t = np.arange(1, a.horizon + 1)[:, None] / a.horizon
            act = np.repeat(q[None], a.horizon, 0)
            act[:, 0] += 0.05 * t[:, 0]
            act[:, 3] += 0.04 * t[:, 0]
            grip = np.clip((n - 1) * 1.0 + t[:, 0] - 1.0, 0, 1) if n >= 2 else np.zeros(a.horizon)
            out = np.concatenate([act, grip[:, None]], 1).astype(np.float32)
            if a.bad_shape_at and n == a.bad_shape_at:
                out = out[:, :7]
            ws.send(packb(out))

    with serve(handler, "127.0.0.1", a.port, compression=None, max_size=None) as srv:
        logging.info("listening on ws://127.0.0.1:%d", a.port)
        srv.serve_forever()


if __name__ == "__main__":
    main()
