#!/usr/bin/env python3
"""Run DreamZero-DROID (cloud) on one or both arms of the bimanual Piper X rig.

Default is WATCH mode: cameras -> DreamZero -> retargeted Piper targets are logged, the arms do not move.
--execute streams the targets with move_p, after an Enter per chunk (--no-confirm to skip; one arm only).

  # 1. API check with DROID sample videos, no robot (works anywhere):
  python run_dream.py --host HOST --port PORT --source video --chunks 5
  # 2. live rig, everything from the shared calibration (~/piper_rig_data/calibration.json), arm read-only:
  python run_dream.py --calib --arm right --host HOST --port PORT --source cams --robot piper --chunks 5
  # 3. both arms: one DreamZero server PER ARM (a server keeps one session; a new session_id resets it):
  python run_dream.py --calib --arm both --server-left localhost:8000 --server-right localhost:8001 \
      --source cams --robot piper --chunks 5
  # 4. moving: add --execute (one arm, Enter per chunk first). --async overlaps inference with motion.
  # without a calibration file (old flags, one arm):
  python run_dream.py --source cams --ext0 /dev/video0 --wrist /dev/video4 --robot piper --can can_right ...

Frame schedule and observation keys follow upstream test_client_AR.py: first call 1 frame per camera, then 4 frames
per camera taken at steps 0, 7, 15, 23 of the last 24 executed steps; 180x320 RGB uint8; Franka state is the virtual
Franka (retarget.py); actions (24, 8) absolute joint positions + gripper at 15 Hz.
With --calib, DROID's second exterior camera is the OTHER eye of the external stereo camera (the rig has one).
"""
import argparse
import json
import logging
import os
import sys
import threading
import time
import uuid
from pathlib import Path

import numpy as np

import hw
import rig_config
from dz_client import DreamZeroClient
from loop import ArmLoop, SharedBar, build_sources, close_sources, run_arms
from retarget import FRANKA_HOME, Retargeter, RetargetCfg

HERE = Path(__file__).resolve().parent
KEYS = ["observation/exterior_image_0_left", "observation/exterior_image_1_left", "observation/wrist_image_left"]
OFFSETS = [-23, -16, -8, 0]   # upstream RELATIVE_OFFSETS for a 24-step chunk


def capture_steps(n):
    return sorted({int(np.clip(round(n - 1 + o * n / 24.0), 0, n - 1)) for o in OFFSETS})


class DreamModel:
    name, keys, history = "dream", KEYS, 24

    def __init__(self, host, port, uri, connect_timeout_s, prompt):
        self.client = DreamZeroClient(host=host, port=port, uri=uri, connect_timeout_s=connect_timeout_s)
        md = self.metadata = self.client.metadata or {}
        if md.get("action_space", "joint_position") != "joint_position" or md.get("n_external_cameras", 2) != 2 \
                or not md.get("needs_wrist_camera", True):
            self.client.close()
            sys.exit(f"server {self.client.uri} is not a DreamZero-DROID joint-position policy: {md}")
        self.res = tuple(md.get("image_resolution") or (180, 320))
        self.exec_horizon = 24
        self.prompt, self.session = prompt, str(uuid.uuid4())
        self.last_raw = None

    def frames_for(self, first, hist_len):
        if first or hist_len == 0:
            return None
        n = min(24, hist_len)
        return [hist_len - n + i for i in capture_steps(n)]

    def obs(self, frames, q7, g):
        o = dict(frames)
        o.update({"observation/joint_position": np.asarray(q7, np.float32),
                  "observation/cartesian_position": np.zeros(6, np.float32),
                  "observation/gripper_position": np.array([g], np.float32),
                  "prompt": self.prompt, "session_id": self.session})
        return o

    def infer(self, obs, q7, g):
        A = self.client.infer(obs)
        self.exec_horizon = len(A)
        return A

    def reconnect(self):
        self.client.connect()

    def reset(self):
        return self.client.reset({})          # upstream server writes its dream video on reset

    def close(self):
        self.client.close()


def parse_server(s):
    """'host:port' or 'ws://...' -> (host, port, uri)."""
    if s.startswith(("ws://", "wss://")):
        return None, None, s
    host, _, port = s.rpartition(":")
    return host or "localhost", int(port), None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default=os.environ.get("DZ_HOST", "localhost"))
    ap.add_argument("--port", type=int, default=int(os.environ.get("DZ_PORT", "8000")))
    ap.add_argument("--uri", default=os.environ.get("DZ_URI"), help="full ws:// or wss:// URI (overrides host/port)")
    ap.add_argument("--server-left", help="server for the left arm: host:port or ws:// URI (--arm both)")
    ap.add_argument("--server-right", help="server for the right arm: host:port or ws:// URI (--arm both)")
    ap.add_argument("--prompt", default="pick up the object and put it in the bowl")
    ap.add_argument("--calib", nargs="?", const=str(rig_config.DEFAULT_CALIB),
                    help=f"shared rig calibration (default path {rig_config.DEFAULT_CALIB}): CAN, cameras, stereo eye, "
                         "base yaw, gripper, z floor, speed cap, world box / table / keep-apart guard")
    ap.add_argument("--arm", choices=["left", "right", "both"], default="right")
    ap.add_argument("--source", choices=["video", "cams", "synthetic"], default="video")
    ap.add_argument("--videos", default=str(HERE / "sample_videos"), help="folder with the 3 DROID-named MP4s")
    ap.add_argument("--ext0", help="camera device / video file for external camera 0 (DROID exterior 1)")
    ap.add_argument("--ext1", help="camera device / video file for external camera 1 (DROID exterior 2)")
    ap.add_argument("--wrist", help="camera device / video file for the chosen arm's wrist camera")
    ap.add_argument("--robot", choices=["none", "fake", "piper"], default="none")
    ap.add_argument("--can", help="CAN interface of the arm (default: calibration, else can0)")
    ap.add_argument("--execute", action="store_true", help="move the arm (default: watch only)")
    ap.add_argument("--no-confirm", action="store_true", help="with --execute: do not wait for Enter per chunk")
    ap.add_argument("--speed-percent", type=int, help="default 20; never above the calibration's speed cap")
    ap.add_argument("--chunks", type=int, default=5)
    ap.add_argument("--hz", type=float, default=15.0, help="DROID control rate of the action chunk")
    ap.add_argument("--slowdown", type=float, default=2.0, help="play each chunk this many times slower on the arm")
    ap.add_argument("--realtime", choices=["auto", "yes", "no"], default="auto",
                    help="sleep between steps (auto: yes for cams, --execute or --async)")
    ap.add_argument("--async", dest="async_", action="store_true",
                    help="infer the next chunk while the current one plays (needs --no-confirm with --execute)")
    ap.add_argument("--blend-steps", type=int, default=4, help="--async: steps cross-faded from old to new chunk")
    ap.add_argument("--trigger-margin", type=int, default=2, help="--async: request this many steps before needed")
    ap.add_argument("--scale", type=float, default=0.7)
    ap.add_argument("--box-cm", type=float, default=12.0)
    ap.add_argument("--z-min-cm", type=float, help="default 5; with --calib the stricter of this and the table floor")
    ap.add_argument("--max-step-cm", type=float, default=1.0)
    ap.add_argument("--max-rot-deg", type=float, default=30.0)
    ap.add_argument("--no-rotation", action="store_true")
    ap.add_argument("--base-yaw-deg", type=float, help="Piper base yaw vs. the camera-facing forward axis")
    ap.add_argument("--gripper-max-mm", type=float, help="default 70; with --calib the smaller of this and the file")
    ap.add_argument("--connect-timeout-s", type=float, default=60.0)
    ap.add_argument("--run", default=time.strftime("%Y%m%d_%H%M%S"))
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s", stream=sys.stderr)

    arms = ["left", "right"] if a.arm == "both" else [a.arm]
    if a.execute and a.robot != "piper":
        a.execute = a.robot == "fake"      # --execute with the fake arm exercises the streaming path
    if len(arms) == 2:
        if not a.calib:
            sys.exit("--arm both needs --calib (per-arm CAN, cameras and base yaw come from the calibration)")
        if not (a.server_left and a.server_right) or a.server_left == a.server_right:
            sys.exit("--arm both needs two DIFFERENT servers (--server-left, --server-right): one DreamZero server "
                     "keeps one session, and a new session_id resets its state (socket_test_optimized_AR.py:256)")
        if a.execute and not a.no_confirm:
            sys.exit("--arm both --execute needs --no-confirm (two arms cannot share the Enter prompt); "
                     "do the first motion with one arm (TODO F)")
        for f in ("ext0", "ext1", "wrist", "can"):
            if getattr(a, f):
                sys.exit(f"--{f} is per arm: with --arm both the devices come from the calibration")
    if a.async_ and a.execute and not a.no_confirm:
        sys.exit("--async with --execute needs --no-confirm (the arm keeps moving while the next chunk is computed); "
                 "run the first motions without --async")

    # ---- per-arm settings: calibration (if any) merged with explicit flags; clamps only get stricter
    cal = rig_config.load_checked(a.calib, a.execute) if a.calib else None
    st = {}
    for arm in arms:
        c = rig_config.arm_settings(cal, arm) if cal else {}
        m = rig_config.merge
        st[arm] = {"can": m(a.can, c.get("can"), "can0", "pick", "can"),
                   "wrist": m(a.wrist, c.get("wrist"), None, "pick", "wrist"),
                   "base_yaw_deg": m(a.base_yaw_deg, c.get("base_yaw_deg"), 0.0, "pick", "base yaw"),
                   "gripper_max_mm": m(a.gripper_max_mm, c.get("gripper_max_mm"), 70.0, "min", "--gripper-max-mm"),
                   "z_min_cm": m(a.z_min_cm, c.get("z_min_cm"), 5.0, "max", "--z-min-cm"),
                   "speed_percent": m(a.speed_percent, c.get("speed_percent_max"), 20, "min", "--speed-percent")}
        if cal and a.base_yaw_deg is not None and abs(a.base_yaw_deg - c["base_yaw_deg"]) > 1.0:
            logging.warning("%s: --base-yaw-deg %.1f differs from the calibration's %.1f", arm, a.base_yaw_deg,
                            c["base_yaw_deg"])
        if cal:
            st[arm]["calib"] = c
    c0 = st[arms[0]].get("calib", {})
    ext0 = a.ext0 or c0.get("ext")
    ext1 = a.ext1 or (c0.get("ext") if cal else None) or ext0
    streams = {}
    if cal:   # stereo crop for every device that came from the calibration
        if not a.ext0:
            streams["ext0"] = c0["ext_stream"]
        if not a.ext1:
            streams["ext1"] = c0["ext_other_eye_stream"]
        for arm in arms:
            if not a.wrist:
                streams[f"wrist_{arm}"] = st[arm]["calib"]["wrist_stream"]

    out = HERE / "runs" / a.run
    out.mkdir(parents=True, exist_ok=True)
    (out / "args.json").write_text(json.dumps({"args": vars(a), "per_arm": st}, indent=1, default=str))

    # ---- servers (one per arm)
    servers = {}
    for arm in arms:
        s = getattr(a, f"server_{arm}")
        servers[arm] = parse_server(s) if s else (a.host, a.port, a.uri)
    models = {}
    try:
        for arm in arms:
            models[arm] = DreamModel(*servers[arm], a.connect_timeout_s, a.prompt)
    except BaseException:
        for mdl in models.values():
            mdl.close()
        raise
    for arm in arms:
        (out / (f"server_metadata_{arm}.json" if len(arms) == 2 else "server_metadata.json")).write_text(
            json.dumps(models[arm].metadata, indent=1, default=str))
    res = models[arms[0]].res

    # ---- cameras
    if a.source == "cams" and not (ext0 and all(st[x]["wrist"] for x in arms)):
        sys.exit("--source cams needs the external and wrist cameras: --calib, or --ext0 and --wrist")
    d = Path(a.videos)
    if a.source == "video":
        vids = {"ext0": a.ext0 or str(d / "exterior_image_1_left.mp4"),
                "ext1": a.ext1 or str(d / "exterior_image_2_left.mp4")}
        for arm in arms:
            vids[f"wrist_{arm}"] = (a.wrist if len(arms) == 1 and a.wrist else str(d / "wrist_image_left.mp4"))
        sources = build_sources("video", arms, videos=vids)     # recorded DROID videos are mono: no eye crop
    elif a.source == "cams":
        cams = {"ext0": ext0, "ext1": ext1, **{f"wrist_{x}": st[x]["wrist"] for x in arms}}
        sources = build_sources("cams", arms, cams=cams, streams=streams)
    else:
        sources = build_sources("synthetic", arms, cams={"ext0": 0, "ext1": 0, **{f"wrist_{x}": 0 for x in arms}},
                                res=res)

    # ---- arms, guard, loops
    hw_arms = {}
    loops, stop = [], threading.Event()
    guard = rig_config.guard_for(cal, arms) if cal else None
    bar = SharedBar(a.chunks * len(arms), "dream chunks")
    realtime = a.realtime == "yes" or (a.realtime == "auto" and (a.source == "cams" or a.execute or a.async_))
    try:
        for arm in arms:
            hw_arms[arm] = hw.PiperX(channel=st[arm]["can"]) if a.robot == "piper" else \
                hw.FakeArm() if a.robot == "fake" else None
        for arm in arms:
            ha, s_ = hw_arms[arm], st[arm]
            pose0 = ha.pose() if ha else np.array([0.25, 0.0, 0.25, 0.0, np.pi / 2, 0.0])
            w0 = ha.gripper_width() if ha else None
            cfg = RetargetCfg(scale=a.scale, box_m=a.box_cm / 100, z_min_m=s_["z_min_cm"] / 100,
                              max_step_m=a.max_step_cm / 100, max_rot_rad=np.deg2rad(a.max_rot_deg),
                              use_rotation=not a.no_rotation, base_yaw_rad=np.deg2rad(s_["base_yaw_deg"]),
                              gripper_max_m=s_["gripper_max_mm"] / 1000)
            g0 = 0.0 if w0 is None else float(np.clip(1 - w0 / cfg.gripper_max_m, 0, 1))
            logging.info("%s arm (%s): start pose %s gripper %s | yaw %.1f deg, z floor %.1f cm, speed %d%%", arm,
                         s_["can"], np.round(pose0, 4).tolist(), w0, s_["base_yaw_deg"], s_["z_min_cm"],
                         s_["speed_percent"])
            if guard is not None:
                guard.commit(arm, pose0)
            sub = out / arm if len(arms) == 2 else out
            loops.append(ArmLoop(arm, models[arm], sources[arm],
                                 {KEYS[0]: "ext0", KEYS[1]: "ext1", KEYS[2]: f"wrist_{arm}"}, ha,
                                 Retargeter(cfg, FRANKA_HOME.copy(), pose0), pose0, FRANKA_HOME.copy(), g0, sub,
                                 chunks=a.chunks, dt=a.slowdown / a.hz, realtime=realtime, execute=a.execute,
                                 confirm=not a.no_confirm, async_=a.async_, blend_steps=a.blend_steps,
                                 trigger_margin=a.trigger_margin, guard=guard, bar=bar, stop=stop))
        if guard is not None:
            for lp in loops:
                v = guard.violations(lp.name, lp.pose0)
                if v and a.execute:
                    sys.exit(f"{lp.name} arm start pose breaks the calibrated limits: {v}. Jog it inside first.")
                for t in v:
                    logging.warning("%s arm start pose: %s (watch-only, so continuing)", lp.name, t)
        if a.execute:
            for arm in arms:
                hw_arms[arm].enable(st[arm]["speed_percent"])
            logging.info("ARM(S) ENABLED. Ctrl+C stops streaming; the arm then holds its last target.")
        errors = run_arms(loops, stop)
    finally:
        bar.close()
        for arm, mdl in models.items():
            try:
                logging.info("%s server reset: %s", arm, mdl.reset())
            except Exception as e:  # noqa: BLE001
                logging.warning("%s reset failed: %r", arm, e)
            mdl.close()
        close_sources(sources)
        for ha in hw_arms.values():
            if ha:
                ha.close()
        if loops:
            sums = {lp.name: dict(lp.summary(), uri=models[lp.name].client.uri) for lp in loops}
            if len(loops) == 1:
                summ = sums[loops[0].name]
            else:
                summ = {"stop_reason": "; ".join(f"{k}: {v['stop_reason']}" for k, v in sums.items()),
                        "chunks": min(v["chunks"] for v in sums.values()), "executed": a.execute, "arms": sums}
            summ["calibration"] = a.calib
            (out / "summary.json").write_text(json.dumps(summ, indent=1, default=str))
            for k, v in sums.items():
                logging.info("%s: stop %s | %d chunks | latency %s | clamped %d | guard %s%s", k, v["stop_reason"],
                             v["chunks"], v["latency_s"]["all"], v["steps_clamped"], v["guard"],
                             f" | async {v['async']}" if v["async"] else "")
            logging.info("run folder %s", out)
        if a.execute:
            logging.info("arm(s) left ENABLED, holding the last target (not disabled on purpose).")
    if errors:
        sys.exit(f"arm loop error(s): {errors}")


if __name__ == "__main__":
    main()
