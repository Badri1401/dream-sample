"""Chunked-policy control loop for ONE Piper arm, shared by run_dream.py (DreamZero) and run_pi.py (pi0.5).

A model adapter turns camera frames + the virtual Franka state into a chunk of ABSOLUTE virtual Franka joint positions
+ gripper (N, 8); this loop retargets each row onto the Piper (retarget.py), applies the world guard (safety.py),
streams it to the arm (or only logs it: watch mode) and builds the next observation.

Two schedules:
- sync (default): infer -> play exec_horizon steps -> infer ... The arm holds still while the model thinks.
- async (--async): the next inference starts while the current chunk is still playing, when the steps left
  <= trigger = ceil(latency / dt) + margin. The reply was computed from an observation d steps old, so its first d rows
  are dropped (they are in the past), and the first --blend-steps rows are cross-faded from the old plan to the new
  one (linear weights) so the target does not jump. If the queue runs dry before the reply, the arm holds its last
  target ("starved" steps). This is our own design: upstream DreamZero and openpi's DROID example run synchronously.

Model adapter interface (duck-typed):
  name, keys (model image keys), res (h, w), exec_horizon, history (frames kept per step; 0 = read fresh only)
  optional prep(img) -> model-sized image (default: plain resize to res)
  frames_for(first, hist_len) -> None (read one fresh frame per key) or list of history indices (oldest first)
  obs(frames {key: (h,w,3) or (T,h,w,3)}, q7, g) -> dict ;  infer(obs, q7, g) -> (N, 8) absolute ; last_raw
  reconnect() ; reset() -> str ; close()
"""
import copy
import json
import logging
import math
import sys
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np

import hw
from progress import Progress


def resize(img, hw_):
    h, w = hw_
    return img if img.shape[:2] == (h, w) else cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA)


def contact_sheet(frames, keys, path):
    rows = [np.concatenate(list(f) if f.ndim == 4 else [f], 1) for f in (frames[k] for k in keys)]
    w = max(r.shape[1] for r in rows)
    rows = [np.pad(r, ((0, 0), (0, w - r.shape[1]), (0, 0))) for r in rows]
    cv2.imwrite(str(path), cv2.cvtColor(np.concatenate(rows, 0), cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 80])


def summarize_targets(targets, widths, pose0):
    t = np.array(targets)
    off = t[:, :3] - np.asarray(pose0[:3])
    return (f"max offset from start {np.abs(off).max() * 100:.1f} cm "
            f"(x {off[:, 0].min() * 100:+.1f}..{off[:, 0].max() * 100:+.1f}, y {off[:, 1].min() * 100:+.1f}.."
            f"{off[:, 1].max() * 100:+.1f}, z {off[:, 2].min() * 100:+.1f}..{off[:, 2].max() * 100:+.1f} cm), "
            f"gripper {min(widths) * 1000:.0f}..{max(widths) * 1000:.0f} mm")


def is_conn_error(e):
    return "ConnectionClosed" in type(e).__name__ or isinstance(e, (ConnectionError, OSError))


def splice(old_rows, new_rows, blend_steps):
    """Cross-fade the first blend_steps of new_rows from the still-queued old_rows. Arrays (n, 8) -> (m, 8)."""
    new = np.array(new_rows, dtype=np.float64, copy=True)
    nb = min(blend_steps, len(old_rows), len(new))
    for i in range(nb):
        w = (i + 1) / (nb + 1)
        new[i] = (1 - w) * np.asarray(old_rows[i], float) + w * new[i]
    return new


class SharedBar:
    """One progress line for all arms (threads)."""

    def __init__(self, total, label):
        self.p, self.lock, self.notes = Progress(total, label=label), threading.Lock(), {}

    def note(self, arm, text):
        with self.lock:
            self.notes[arm] = text
            self.p.set_note(" | ".join(f"{k}: {v}" for k, v in self.notes.items()))

    def step(self, arm, text):
        with self.lock:
            self.notes[arm] = text
            self.p.step(1, note=" | ".join(f"{k}: {v}" for k, v in self.notes.items()))

    def write(self, text):
        sys.stderr.write("\r\033[K" + text + "\n")

    def close(self):
        self.p.close()


class ArmLoop:
    def __init__(self, name, model, src, cam_map, arm, rt, pose0, q0, g0, out, *, chunks, dt, realtime, execute,
                 confirm, async_=False, blend_steps=4, trigger_margin=2, guard=None, bar=None, stop=None):
        self.name, self.model, self.src, self.cam_map, self.arm, self.rt = name, model, src, cam_map, arm, rt
        self.pose0, self.q, self.g, self.out = np.asarray(pose0, float), np.asarray(q0, float), float(g0), out
        self.chunks, self.dt, self.realtime, self.execute, self.confirm = chunks, dt, realtime or async_, execute, confirm
        self.async_, self.blend_steps, self.trigger_margin, self.guard = async_, blend_steps, trigger_margin, guard
        self.bar = bar or SharedBar(chunks, f"{model.name} chunks")
        self.own_bar = bar is None
        self.stop = stop or threading.Event()
        self.hist = deque(maxlen=max(1, model.history))
        self.lat, self.n_actions, self.act_min, self.act_max = [], 0, None, None
        self.splice_delays, self.starved, self.late, self.steps = [], 0, 0, 0
        self.stop_reason, self.prev_sent = "done", self.pose0.copy()
        out.mkdir(parents=True, exist_ok=True)
        self.log_f = open(out / "steps.jsonl", "a")

    # ---------------------------------------------------------------- observation
    def read_frame(self):
        prep = getattr(self.model, "prep", None)     # e.g. pi0.5 letterbox (resize_with_pad); default plain resize
        return {k: prep(self.src.read(sk)) if prep else resize(self.src.read(sk), self.model.res)
                for k, sk in self.cam_map.items()}

    def make_obs(self, first):
        idx = self.model.frames_for(first, len(self.hist))
        if idx is None or not self.hist:
            frames = self.read_frame()
        else:
            h = list(self.hist)
            frames = {k: np.stack([h[i][k] for i in idx]) for k in self.model.keys}
        return frames, self.model.obs(frames, self.q.astype(np.float32), self.g)

    def timed_infer(self, obs, q, g):
        t0 = time.time()
        try:
            A = self.model.infer(obs, q, g)
        except Exception as e:  # dropped socket: reconnect once and resend the same observation
            if not is_conn_error(e):
                raise
            logging.warning("%s: connection lost (%r): reconnecting once", self.name, e)
            self.model.reconnect()
            A = self.model.infer(obs, q, g)
        return np.asarray(A, float), time.time() - t0, getattr(self.model, "last_raw", None)

    def trigger(self):
        lat = np.mean(self.lat[-3:]) if self.lat else 1.0
        return int(np.clip(math.ceil(lat / self.dt) + self.trigger_margin, 1, max(1, self.model.exec_horizon - 1)))

    # ---------------------------------------------------------------- one step
    def plan(self, row):
        p, info = self.rt.target(row[:7])
        w = self.rt.gripper_width(row[7])
        why = []
        if self.guard is not None:
            p, why = self.guard.filter(self.name, p, self.prev_sent)
            self.rt.last = p[:3].copy()          # step limit relative to what is really sent (after a hold)
        return p, w, info["clamped"], why

    def preview(self, rows):
        rt, saved = copy.deepcopy(self.rt), self.rt.clamp_count
        ts, ws = [], []
        for r in rows:
            p, _ = rt.target(r[:7]); ts.append(p); ws.append(rt.gripper_width(r[7]))
        self.rt.clamp_count = saved
        return summarize_targets(ts, ws, self.pose0)

    def run_step(self, row, chunk, k):
        p, w, clamped, why = self.plan(row)
        if self.execute:
            self.arm.move(p, w)
        self.prev_sent = p
        self.log_f.write(json.dumps({"arm": self.name, "chunk": chunk, "step": k, "t": round(time.time(), 4),
                                     "franka_q": np.round(row[:7], 5).tolist(), "gripper": round(float(row[7]), 4),
                                     "piper_target": np.round(p, 5).tolist(), "width_m": round(w, 5),
                                     "clamped": clamped, "guard": why, "sent": self.execute}) + "\n")
        self.q, self.g = np.asarray(row[:7], float), float(np.clip(row[7], 0, 1))
        self.steps += 1

    # ---------------------------------------------------------------- reply handling
    def accept(self, A, lat, raw, c, d, queue):
        """Store a reply; returns False if the operator stopped."""
        self.lat.append(lat)
        np.save(self.out / f"actions_{c:03d}.npy", A)
        if raw is not None:
            np.save(self.out / f"raw_{c:03d}.npy", raw)
        self.n_actions += len(A)
        self.act_min = A.min(0) if self.act_min is None else np.minimum(self.act_min, A.min(0))
        self.act_max = A.max(0) if self.act_max is None else np.maximum(self.act_max, A.max(0))
        H = self.model.exec_horizon
        if self.async_ and not getattr(self, "_warned_slow", False) and lat > 0.5 * H * self.dt:
            # one request in flight: each reply yields H - d new rows (d ~ latency in steps), so with latency over half
            # a chunk the queue runs dry every cycle and async moves LESS than sync
            self._warned_slow = True
            logging.warning("%s: --async: model latency %.2fs is slower than half a chunk (%d steps x %.3fs = %.2fs): "
                            "the arm will starve between chunks. Raise --slowdown so a chunk lasts >= 2.2x latency "
                            "(about x%.1f of the current value) or run without --async.", self.name, lat, H, self.dt,
                            H * self.dt, 2.2 * lat / (H * self.dt))
        if d >= len(A):
            self.late += 1
            logging.warning("%s: reply %d is %d steps old, longer than the chunk (%d): dropped", self.name, c, d, len(A))
            return True
        keep = A[d:max(H, min(len(A), d + 1))]
        rows = splice([r for r, _, _ in queue], keep, self.blend_steps) if queue else keep
        if d or queue:
            self.splice_delays.append(int(d))
        if self.execute and self.confirm:
            sys.stderr.write("\n")
            ans = input(f"[{self.name}] chunk {c}: {self.preview(rows)}\n  Enter = run on the arm, q = stop: ")
            if ans.strip().lower().startswith("q"):
                self.stop_reason = "operator stop"
                return False
        queue.clear()
        queue.extend((r, c, k + d) for k, r in enumerate(rows))
        self.bar.step(self.name, f"chunk {c}: {lat:.1f}s, clamps {self.rt.clamp_count}"
                      + (f", d={d}" if self.async_ else ""))
        return True

    # ---------------------------------------------------------------- main loop
    def run(self):
        queue, pending, n_req, first = deque(), None, 0, True
        pool = ThreadPoolExecutor(1) if self.async_ else None
        next_tick = time.time()
        try:
            while True:
                if self.stop.is_set():
                    self.stop_reason = "stopped (Ctrl+C or the other arm)" if self.stop_reason == "done" else self.stop_reason
                    break
                want = n_req < self.chunks and pending is None and \
                    (not queue or (self.async_ and n_req > 0 and len(queue) <= self.trigger()))
                if want and self.src.exhausted(ahead=self.model.exec_horizon):
                    self.stop_reason, n_req, want = "video ended", self.chunks, False
                if want:
                    frames, obs = self.make_obs(first)
                    first = False
                    contact_sheet(frames, self.model.keys, self.out / f"obs_{n_req:03d}.jpg")
                    if self.async_ and queue:
                        pending = (pool.submit(self.timed_infer, obs, self.q.copy(), self.g), self.steps, n_req)
                    else:
                        self.bar.note(self.name, f"chunk {n_req}: waiting for {self.model.name}")
                        A, lat, raw = self.timed_infer(obs, self.q.copy(), self.g)
                        if not self.accept(A, lat, raw, n_req, 0, queue):
                            break
                        next_tick = time.time()
                    n_req += 1
                if pending is not None and pending[0].done():
                    A, lat, raw = pending[0].result()          # re-raises a server error here
                    if not self.accept(A, lat, raw, pending[2], self.steps - pending[1], queue):
                        break
                    pending = None
                if queue:
                    if self.model.history:
                        self.hist.append(self.read_frame())    # frame seen before this step is executed
                    row, c, k = queue.popleft()
                    self.run_step(row, c, k)
                    self.src.tick()
                elif pending is not None:
                    self.starved += 1                          # arm holds its last target
                elif n_req >= self.chunks:
                    break
                else:
                    continue
                if self.realtime:
                    next_tick += self.dt
                    now = time.time()
                    if next_tick < now - self.dt:              # fell behind (slow camera/CPU): do not burst
                        next_tick = now
                    time.sleep(max(0.0, next_tick - now))
                elif pending is not None:
                    time.sleep(0.002)
                self.log_f.flush()
        except KeyboardInterrupt:
            self.stop_reason = "Ctrl+C"
            self.stop.set()
        except Exception as e:
            self.stop_reason = f"error: {e!r}"[:300]
            self.stop.set()
            raise
        finally:
            if pool is not None:
                pool.shutdown(wait=False, cancel_futures=True) if sys.version_info >= (3, 9) else pool.shutdown(wait=False)
            self.log_f.close()
            if self.own_bar:
                self.bar.close()

    def summary(self):
        lat = self.lat
        return {"arm": self.name, "stop_reason": self.stop_reason, "chunks": len(lat), "steps": self.steps,
                "latency_s": {"first": lat[0] if lat else None,
                              "mean_after_first": float(np.mean(lat[1:])) if len(lat) > 1 else None,
                              "all": [round(x, 3) for x in lat]},
                "action_min": None if self.act_min is None else np.round(self.act_min, 4).tolist(),
                "action_max": None if self.act_max is None else np.round(self.act_max, 4).tolist(),
                "steps_clamped": self.rt.clamp_count,
                "guard": None if self.guard is None else self.guard.counts.get(self.name, {}),
                "async": {"on": self.async_, "splice_delays": self.splice_delays, "starved_steps": self.starved,
                          "late_replies": self.late, "blend_steps": self.blend_steps} if self.async_ else None,
                "executed": self.execute, "arm_start_pose": self.pose0.tolist()}


# -------------------------------------------------------------------------------------------- camera sources
def build_sources(kind, arms, cams=None, streams=None, videos=None, res=(180, 320)):
    """-> {arm: source}. cams/videos/streams are keyed by SOURCE keys (ext0, ext1, wrist_left, wrist_right).
    Live cameras: ONE LiveCams shared by both arms (grabber threads, read() is thread-safe).
    Video/synthetic: one source per arm (each advances with its own arm's steps)."""
    if kind == "cams":
        shared = hw.LiveCams(cams, streams=streams)
        logging.info("camera modes as delivered: %s", shared.modes)
        return {a: shared for a in arms}
    if kind == "video":
        return {a: hw.VideoFiles(videos, streams=streams) for a in arms}
    keys = sorted({k for k in (videos or cams or {})} or {"ext0", "ext1", "wrist_left", "wrist_right"})
    return {a: hw.Synthetic(keys, *res) for a in arms}


def close_sources(sources):
    for s in {id(s): s for s in sources.values()}.values():
        s.close()


def run_arms(loops, stop):
    """One arm: run in this thread (Ctrl+C and input() work as before). Two arms: one thread each; the first error or
    Ctrl+C sets `stop`, the other arm then stops streaming and holds its last target."""
    if len(loops) == 1:
        loops[0].run()
        return []
    errors = []

    def body(lp):
        try:
            lp.run()
        except Exception as e:  # noqa: BLE001
            errors.append((lp.name, e))
            logging.error("%s arm loop failed: %r", lp.name, e)

    ths = [threading.Thread(target=body, args=(lp,), daemon=True) for lp in loops]
    for th in ths:
        th.start()
    try:
        while any(th.is_alive() for th in ths):
            for th in ths:
                th.join(timeout=0.2)
    except KeyboardInterrupt:
        stop.set()
        for lp in loops:
            lp.stop_reason = "Ctrl+C"
        for th in ths:
            th.join(timeout=5)
    return errors


def _selftest():
    old = np.zeros((5, 8)); new = np.ones((6, 8))
    s = splice(old, new, 3)
    assert np.allclose(s[:, 0], [0.25, 0.5, 0.75, 1, 1, 1]), s[:, 0]
    assert np.allclose(splice(old[:1], new, 3)[:, 0], [0.5, 1, 1, 1, 1, 1])
    assert np.allclose(splice(old, new, 0), new)
    print("loop selftest OK  (splice/blend weights)")


if __name__ == "__main__":
    _selftest()
