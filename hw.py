"""Cameras and Piper X arms. Real hardware only through classes here; fakes for tests.

Piper X calls follow pyAgxArm (github.com/agilexrobotics/pyAgxArm, demos/piper_x/test1.py and docs/piper/piper_api.md):
ArmModel.PIPER_X, connect(), get_flange_pose() -> [x,y,z,roll,pitch,yaw] (m, rad), enable(), set_speed_percent(),
move_p(pose), init_effector(OPTIONS.EFFECTOR.AGX_GRIPPER).move_gripper_m(width_m, force_N), get_gripper_status().
This module never calls disable(): on Piper that drops the arm.
"""
import os
import threading
import time

import cv2
import numpy as np


# ----------------------------------------------------------------------------------------------- cameras
class VideoFiles:
    """Replays recorded MP4s, one per camera key; frame index advances with the control step (15 fps assumed)."""

    def __init__(self, paths: dict, streams=None):
        self.frames, self.streams, done = {}, dict(streams or {}), {}
        for k, p in paths.items():
            if p in done:              # two keys on one file (e.g. both eyes of one stereo recording)
                self.frames[k] = done[p]
                continue
            cap, fr = cv2.VideoCapture(p), []
            while True:
                ok, f = cap.read()
                if not ok:
                    break
                fr.append(cv2.cvtColor(f, cv2.COLOR_BGR2RGB))
            cap.release()
            if not fr:
                raise RuntimeError(f"no frames in {p}")
            self.frames[k] = done[p] = np.stack(fr)
        self.n = min(len(v) for v in self.frames.values())
        self.i = 0
        for k in self.frames:          # same early check as LiveCams
            crop_stereo(self.frames[k][0], self.streams.get(k), k)

    def tick(self):
        self.i += 1

    def exhausted(self, ahead=0):
        return self.i + ahead >= self.n

    def read(self, key):
        return crop_stereo(self.frames[key][min(self.i, self.n - 1)], self.streams.get(key), key)

    def close(self):
        pass


def crop_stereo(img, stream, key="camera"):
    """Side-by-side stereo frame -> one eye, as named by the calibration's `stream` block
    ({"layout": "side_by_side", "eye": "left"|"right", ...}). Other layouts (or stream None) pass through.
    Unlike piper_rig.rig_calib.crop_eye this FAILS when the frame is not side-by-side (w/h < 2.4: the driver gave a
    single-eye or 4:3 mode), because feeding half a mono frame to a model silently is worse than stopping."""
    if not stream or stream.get("layout") != "side_by_side":
        return img
    h, w = img.shape[:2]
    if w / h < 2.4:   # ORB stereo: 3840x1200 = 3.2 (two 16:10 eyes); one eye 1920x1200 = 1.6
        raise RuntimeError(f"{key}: frame is {w}x{h}, not a side-by-side stereo frame (calibration says "
                           f"{stream.get('width')}x{stream.get('height')} side_by_side). Check the camera mode with "
                           f"piper_rig/cam_probe.py, or fix cameras.<cam>.stream in calibration.json.")
    half = w // 2
    return img[:, :half] if stream.get("eye", "left") == "left" else img[:, half:]


class LiveCams:
    """One grabber thread per device keeps the newest frame, so read() never waits on the camera.

    streams: optional {key: stream block from piper_rig calibration.json} -> the device is opened at that mode
    (width, height, optional fps / fourcc) and read(key) returns that key's eye. Two keys may share one device
    (e.g. the left and right eye of the external stereo camera); the device is then opened once, with the first
    key's mode."""

    def __init__(self, devs: dict, width=640, height=480, streams=None):
        self.caps, self.latest, self._stop = {}, {}, threading.Event()
        self.streams = dict(streams or {})
        shared = {}
        for k, d in devs.items():
            if d in shared:            # same device for two keys (e.g. one external camera): reuse it
                self.caps[k] = shared[d]
                continue
            src = int(d) if str(d).isdigit() else d
            cap = cv2.VideoCapture(src, cv2.CAP_V4L2) if isinstance(src, int) or str(src).startswith("/dev/") \
                else cv2.VideoCapture(src)
            s = self.streams.get(k) or {}
            if s.get("fourcc"):        # e.g. "MJPG": 3840x1200 raw YUYV does not fit USB bandwidth at 30 fps
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*s["fourcc"]))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(s.get("width", width)))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(s.get("height", height)))
            if s.get("fps"):
                cap.set(cv2.CAP_PROP_FPS, float(s["fps"]))
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if not cap.isOpened():
                raise RuntimeError(f"camera {k}: cannot open {d}")
            self.caps[k] = shared[d] = cap
        self._devs = devs
        self._threads = []
        for d, cap in shared.items():
            th = threading.Thread(target=self._grab, args=(d, cap), daemon=True)
            th.start()
            self._threads.append(th)
        t0 = time.time()
        while any(self._devs[k] not in self.latest for k in devs):
            if time.time() - t0 > 5:
                missing = [k for k in devs if self._devs[k] not in self.latest]
                self.close()
                raise RuntimeError(f"no frames from cameras {missing} within 5 s")
            time.sleep(0.05)
        self.modes = {}
        for k in devs:                 # fail now, not mid-run, if a stereo camera came up in a mono mode
            img = self.latest[self._devs[k]][1]
            self.modes[k] = f"{img.shape[1]}x{img.shape[0]}"
            try:
                crop_stereo(img, self.streams.get(k), k)
            except RuntimeError:
                self.close()
                raise

    def _grab(self, d, cap):
        while not self._stop.is_set():
            ok, f = cap.read()
            if ok:
                self.latest[d] = (time.time(), cv2.cvtColor(f, cv2.COLOR_BGR2RGB))

    def tick(self):
        pass

    def exhausted(self, ahead=0):
        return False

    def read(self, key):
        ts, img = self.latest[self._devs[key]]
        if time.time() - ts > 1.0:
            raise RuntimeError(f"camera {key} stale for {time.time() - ts:.1f}s")
        return crop_stereo(img, self.streams.get(key), key)

    def close(self):
        self._stop.set()
        for th in self._threads:
            th.join(timeout=1)
        for cap in {id(c): c for c in self.caps.values()}.values():
            cap.release()


class Synthetic:
    """Moving coloured square: lets the whole loop run with no cameras."""

    def __init__(self, keys, h=180, w=320):
        self.keys, self.h, self.w, self.i = keys, h, w, 0

    def tick(self):
        self.i += 1

    def exhausted(self, ahead=0):
        return False

    def read(self, key):
        img = np.full((self.h, self.w, 3), 40 + 60 * self.keys.index(key), np.uint8)
        x = (self.i * 4) % (self.w - 30)
        img[70:100, x:x + 30] = (230, 120, 30)
        return img

    def close(self):
        pass


# ----------------------------------------------------------------------------------------------- arms
class FakeArm:
    """Stands in for a Piper X: remembers commanded targets, reports them back as the current pose."""

    def __init__(self, pose0=(0.25, 0.0, 0.25, 0.0, np.pi / 2, 0.0), width0=0.07):
        self._pose, self._w, self.sent = np.array(pose0, float), width0, 0

    def pose(self):
        return self._pose.copy()

    def gripper_width(self):
        return self._w

    def enable(self, speed_percent):
        pass

    def move(self, pose, width, force=1.0):
        self._pose, self._w = np.array(pose, float), float(width)
        self.sent += 1

    def close(self):
        pass


class PiperX:
    def __init__(self, channel="can0", interface="socketcan"):
        from pyAgxArm import AgxArmFactory, ArmModel, PiperFW, create_agx_arm_config
        if interface == "socketcan" and not os.path.exists(f"/sys/class/net/{channel}"):
            raise RuntimeError(f"CAN interface {channel} not found: bring it up first (ip link set {channel} up ...)")
        cfg = create_agx_arm_config(robot=ArmModel.PIPER_X, firmeware_version=PiperFW.DEFAULT,
                                    interface=interface, channel=channel)
        self.r = AgxArmFactory.create_arm(cfg)
        self.r.connect()
        self.g = self.r.init_effector(self.r.OPTIONS.EFFECTOR.AGX_GRIPPER)
        self.channel = channel

    def _wait(self, fn, what, timeout=3.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            m = fn()
            if m is not None:
                return m.msg
            time.sleep(0.01)
        raise RuntimeError(f"{self.channel}: no {what} feedback within {timeout:.0f}s (arm powered? CAN bitrate 1M?)")

    def pose(self):
        return np.array(self._wait(self.r.get_flange_pose, "flange pose"), float)

    def gripper_width(self):
        try:
            m = self._wait(self.g.get_gripper_status, "gripper", timeout=1.0)
            return float(m.value) if getattr(m, "mode", "width") == "width" else None
        except RuntimeError:
            return None

    def enable(self, speed_percent):
        t0 = time.time()
        while not self.r.enable():
            if time.time() - t0 > 5:
                raise RuntimeError(f"{self.channel}: enable() failed for 5 s")
            time.sleep(0.01)
        self.r.set_speed_percent(int(speed_percent))

    def move(self, pose, width, force=1.0):
        self.r.move_p([float(v) for v in pose])
        if width is not None:
            self.g.move_gripper_m(float(width), float(force))

    def close(self):
        pass  # leave the arm enabled and holding: never disable() here
