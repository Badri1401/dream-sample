#!/usr/bin/env python3
"""Run DreamZero-DROID (cloud) on one arm of a bimanual Piper X rig.

Default is WATCH mode: cameras -> DreamZero -> retargeted Piper targets are logged, the arm does not move.
--execute streams the targets to the arm with move_p, after an Enter per chunk (--no-confirm to skip).

  # 1. API check with DROID sample videos, no robot (works anywhere):
  python run_dream.py --host HOST --port PORT --source video --chunks 5
  # 2. live cameras, robot read-only:
  python run_dream.py --host HOST --port PORT --source cams --ext0 /dev/video0 --ext1 /dev/video2 \
      --wrist /dev/video4 --robot piper --can can_right --chunks 5
  # 3. same, moving the arm:  add --execute

Frame schedule and observation keys follow upstream test_client_AR.py: first call 1 frame per camera, then 4 frames
per camera taken at steps 0, 7, 15, 23 of the chunk just executed; 180x320 RGB uint8; Franka state is the
virtual Franka (see retarget.py); actions (24, 8) at 15 Hz.
"""
import argparse
import json
import logging
import os
import sys
import time
import uuid
from pathlib import Path

import cv2
import numpy as np

import hw
from dz_client import DreamZeroClient
from progress import Progress
from retarget import FRANKA_HOME, Retargeter, RetargetCfg

HERE = Path(__file__).resolve().parent
KEYS = ["observation/exterior_image_0_left", "observation/exterior_image_1_left", "observation/wrist_image_left"]
OFFSETS = [-23, -16, -8, 0]   # upstream RELATIVE_OFFSETS for a 24-step chunk


def capture_steps(n):
    return sorted({int(np.clip(round(n - 1 + o * n / 24.0), 0, n - 1)) for o in OFFSETS})


def resize(img, hw_):
    h, w = hw_
    return img if img.shape[:2] == (h, w) else cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA)


def contact_sheet(frames_by_key, path):
    rows = [np.concatenate(list(f) if f.ndim == 4 else [f], 1) for f in (frames_by_key[k] for k in KEYS)]
    w = max(r.shape[1] for r in rows)
    rows = [np.pad(r, ((0, 0), (0, w - r.shape[1]), (0, 0))) for r in rows]
    cv2.imwrite(str(path), cv2.cvtColor(np.concatenate(rows, 0), cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 80])


def make_source(a, res):
    if a.source == "video":
        d = Path(a.videos)
        paths = {KEYS[0]: a.ext0 or str(d / "exterior_image_1_left.mp4"),
                 KEYS[1]: a.ext1 or str(d / "exterior_image_2_left.mp4"),
                 KEYS[2]: a.wrist or str(d / "wrist_image_left.mp4")}
        return hw.VideoFiles(paths)
    if a.source == "cams":
        if not (a.ext0 and a.wrist):
            sys.exit("--source cams needs --ext0 and --wrist (and --ext1, else ext0 is used twice)")
        return hw.LiveCams({KEYS[0]: a.ext0, KEYS[1]: a.ext1 or a.ext0, KEYS[2]: a.wrist})
    return hw.Synthetic(KEYS, *res)


def make_arm(a):
    if a.robot == "piper":
        return hw.PiperX(channel=a.can)
    if a.robot == "fake":
        return hw.FakeArm()
    return None


def summarize_chunk(targets, widths, pose0):
    t = np.array(targets)
    off = t[:, :3] - np.asarray(pose0[:3])
    return (f"max offset from start {np.abs(off).max() * 100:.1f} cm "
            f"(x {off[:, 0].min() * 100:+.1f}..{off[:, 0].max() * 100:+.1f}, y {off[:, 1].min() * 100:+.1f}.."
            f"{off[:, 1].max() * 100:+.1f}, z {off[:, 2].min() * 100:+.1f}..{off[:, 2].max() * 100:+.1f} cm), "
            f"gripper {min(widths) * 1000:.0f}..{max(widths) * 1000:.0f} mm")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=os.environ.get("DZ_HOST", "localhost"))
    ap.add_argument("--port", type=int, default=int(os.environ.get("DZ_PORT", "8000")))
    ap.add_argument("--uri", default=os.environ.get("DZ_URI"), help="full ws:// or wss:// URI (overrides host/port)")
    ap.add_argument("--prompt", default="pick up the object and put it in the bowl")
    ap.add_argument("--source", choices=["video", "cams", "synthetic"], default="video")
    ap.add_argument("--videos", default=str(HERE / "sample_videos"), help="folder with the 3 DROID-named MP4s")
    ap.add_argument("--ext0", help="camera device / video file for external camera 0 (DROID exterior 1)")
    ap.add_argument("--ext1", help="camera device / video file for external camera 1 (DROID exterior 2)")
    ap.add_argument("--wrist", help="camera device / video file for the chosen arm's wrist camera")
    ap.add_argument("--robot", choices=["none", "fake", "piper"], default="none")
    ap.add_argument("--can", default="can0", help="CAN interface of the arm DreamZero drives")
    ap.add_argument("--execute", action="store_true", help="move the arm (default: watch only)")
    ap.add_argument("--no-confirm", action="store_true", help="with --execute: do not wait for Enter per chunk")
    ap.add_argument("--speed-percent", type=int, default=20)
    ap.add_argument("--chunks", type=int, default=5)
    ap.add_argument("--hz", type=float, default=15.0, help="DROID control rate of the action chunk")
    ap.add_argument("--slowdown", type=float, default=2.0, help="play each chunk this many times slower on the arm")
    ap.add_argument("--realtime", choices=["auto", "yes", "no"], default="auto",
                    help="sleep between steps (auto: yes for cams or --execute)")
    ap.add_argument("--scale", type=float, default=0.7)
    ap.add_argument("--box-cm", type=float, default=12.0)
    ap.add_argument("--z-min-cm", type=float, default=5.0)
    ap.add_argument("--max-step-cm", type=float, default=1.0)
    ap.add_argument("--max-rot-deg", type=float, default=30.0)
    ap.add_argument("--no-rotation", action="store_true")
    ap.add_argument("--base-yaw-deg", type=float, default=0.0, help="Piper base yaw vs. the camera-facing forward axis")
    ap.add_argument("--gripper-max-mm", type=float, default=70.0)
    ap.add_argument("--connect-timeout-s", type=float, default=60.0)
    ap.add_argument("--run", default=time.strftime("%Y%m%d_%H%M%S"))
    a = ap.parse_args()
    if a.execute and a.robot != "piper":
        a.execute = a.robot == "fake"      # --execute with the fake arm exercises the streaming path
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s", stream=sys.stderr)

    out = HERE / "runs" / a.run
    out.mkdir(parents=True, exist_ok=True)
    (out / "args.json").write_text(json.dumps(vars(a), indent=1))
    log_f = open(out / "steps.jsonl", "a")

    client = DreamZeroClient(host=a.host, port=a.port, uri=a.uri, connect_timeout_s=a.connect_timeout_s)
    md = client.metadata or {}
    (out / "server_metadata.json").write_text(json.dumps(md, indent=1, default=str))
    if md.get("action_space", "joint_position") != "joint_position" or md.get("n_external_cameras", 2) != 2 \
            or not md.get("needs_wrist_camera", True):
        sys.exit(f"server is not a DreamZero-DROID joint-position policy: {md}")
    res = tuple(md.get("image_resolution") or (180, 320))

    src = make_source(a, res)
    arm = make_arm(a)
    cfg = RetargetCfg(scale=a.scale, box_m=a.box_cm / 100, z_min_m=a.z_min_cm / 100, max_step_m=a.max_step_cm / 100,
                      max_rot_rad=np.deg2rad(a.max_rot_deg), use_rotation=not a.no_rotation,
                      base_yaw_rad=np.deg2rad(a.base_yaw_deg), gripper_max_m=a.gripper_max_mm / 1000)
    pose0 = arm.pose() if arm else np.array([0.25, 0.0, 0.25, 0.0, np.pi / 2, 0.0])
    w0 = arm.gripper_width() if arm else None
    logging.info("arm start pose %s gripper %s", np.round(pose0, 4).tolist(), w0)
    q_virtual, g_virtual = FRANKA_HOME.copy(), 0.0 if w0 is None else float(np.clip(1 - w0 / cfg.gripper_max_m, 0, 1))
    rt = Retargeter(cfg, q_virtual, pose0)
    realtime = a.realtime == "yes" or (a.realtime == "auto" and (a.source == "cams" or a.execute))
    dt = a.slowdown / a.hz
    if a.execute:
        arm.enable(a.speed_percent)
        logging.info("ARM ENABLED at %d%% speed. Ctrl+C stops streaming; the arm then holds its last target.",
                     a.speed_percent)

    session = str(uuid.uuid4())
    obs_frames = {k: resize(src.read(k), res) for k in KEYS}   # first call: 1 frame per camera
    all_actions, lat, stop_reason = [], [], "done"
    bar = Progress(a.chunks, label="dream chunks")
    try:
        for c in range(a.chunks):
            obs = dict(obs_frames)
            obs.update({"observation/joint_position": q_virtual.astype(np.float32),
                        "observation/cartesian_position": np.zeros(6, np.float32),
                        "observation/gripper_position": np.array([g_virtual], np.float32),
                        "prompt": a.prompt, "session_id": session})
            contact_sheet(obs_frames, out / f"obs_{c:03d}.jpg")
            bar.set_note(f"chunk {c}: waiting for DreamZero")
            t0 = time.time()
            try:
                A = client.infer(obs)
            except Exception as e:  # dropped socket: reconnect once and resend the same observation
                if "ConnectionClosed" not in type(e).__name__ and not isinstance(e, (ConnectionError, OSError)):
                    raise
                logging.warning("connection lost (%r): reconnecting once", e)
                client.connect()
                A = client.infer(obs)
            lat.append(time.time() - t0)
            all_actions.append(A)
            np.save(out / f"actions_{c:03d}.npy", A)

            targets, widths, infos = [], [], []
            for a_t in A:
                p, info = rt.target(a_t[:7])
                targets.append(p); widths.append(rt.gripper_width(a_t[7])); infos.append(info)
            summary = summarize_chunk(targets, widths, pose0)
            bar.set_note(f"chunk {c}: {lat[-1]:.1f}s, {summary[:60]}")
            if a.execute and not a.no_confirm:
                sys.stderr.write("\n")
                ans = input(f"chunk {c}: {summary}\n  Enter = run on the arm, q = stop: ")
                if ans.strip().lower().startswith("q"):
                    stop_reason = "operator stop"
                    break

            grab = capture_steps(len(A))
            buf = {k: [] for k in KEYS}
            t_next = time.time()
            for k, (a_t, p, w, info) in enumerate(zip(A, targets, widths, infos)):
                if k in grab:
                    for key in KEYS:
                        buf[key].append(resize(src.read(key), res))
                if a.execute:
                    arm.move(p, w)
                log_f.write(json.dumps({"chunk": c, "step": k, "t": time.time(), "franka_q": a_t[:7].round(5).tolist(),
                                        "gripper": round(float(a_t[7]), 4), "piper_target": p.round(5).tolist(),
                                        "width_m": round(w, 5), "clamped": info["clamped"], "sent": a.execute}) + "\n")
                src.tick()
                if realtime:
                    t_next += dt
                    time.sleep(max(0.0, t_next - time.time()))
            log_f.flush()
            q_virtual, g_virtual = A[-1, :7].astype(np.float64), float(np.clip(A[-1, 7], 0, 1))
            obs_frames = {k: np.stack(v) for k, v in buf.items()}
            bar.step(1, note=f"chunk {c}: {lat[-1]:.1f}s, clamps so far {rt.clamp_count}")
            if src.exhausted(ahead=len(A)):
                stop_reason = "video ended"
                break
    except KeyboardInterrupt:
        stop_reason = "Ctrl+C"
    except Exception as e:
        stop_reason = f"error: {e!r}"[:300]
        raise
    finally:
        bar.close()
        try:
            logging.info("server reset: %s", client.reset({}))   # upstream server writes its dream video on reset
        except Exception as e:  # noqa: BLE001
            logging.warning("reset failed: %r", e)
        client.close(); src.close(); log_f.close()
        if arm:
            arm.close()
        acts = np.concatenate(all_actions) if all_actions else np.zeros((0, 8))
        summ = {"stop_reason": stop_reason, "chunks": len(all_actions), "uri": client.uri,
                "latency_s": {"first": lat[0] if lat else None, "mean_after_first": float(np.mean(lat[1:])) if len(lat) > 1 else None,
                              "all": [round(x, 3) for x in lat]},
                "action_min": acts.min(0).round(4).tolist() if len(acts) else None,
                "action_max": acts.max(0).round(4).tolist() if len(acts) else None,
                "steps_clamped": rt.clamp_count, "executed": a.execute, "arm_start_pose": np.asarray(pose0).tolist()}
        (out / "summary.json").write_text(json.dumps(summ, indent=1))
        logging.info("stop: %s | %d chunks | latency %s | clamped steps %d | run folder %s", stop_reason,
                     len(all_actions), summ["latency_s"]["all"], rt.clamp_count, out)
        if a.execute:
            logging.info("arm left ENABLED, holding its last target (not disabled on purpose).")


if __name__ == "__main__":
    main()
