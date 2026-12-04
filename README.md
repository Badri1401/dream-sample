# dream_sample: DreamZero-DROID on the bimanual Piper X rig

**Calibration (shared with the other repo):** `piper_rig/` - one calibration file for the rig, whatever software drives it. Run it with `piper_rig/CALIBRATION_RUNBOOK.md`. The folder is identical in dream-sample and piper-claude-setup.

> Sibling repos on the same rig: [piper-claude-setup](https://github.com/Badri1401/piper-claude-setup) (Claude Opus 5.5)
> and pi-sample (pi0.5-DROID via openpi). `loop.py safety.py rig_config.py retarget.py hw.py` and `piper_rig/` are identical in
> this repo and pi-sample.

DreamZero ([paper](https://arxiv.org/abs/2602.15922), [code](https://github.com/dreamzero0/dreamzero)) is a 14B
world-action model: from 3 camera views + a sentence it "dreams" the next video frames and a chunk of actions.
The released policy checkpoint, **DreamZero-DROID**, was trained on one Franka arm (DROID data). It has never seen a Piper.

This folder sends the Piper cameras to a DreamZero server in the cloud, takes the Franka joint actions it returns,
turns them into hand motion with Franka kinematics, and replays that motion on one Piper arm, or on **both** arms
with one server per arm (`--arm both`).
It is a zero-shot cross-embodiment sample, not a tuned Piper policy: expect rough behaviour.
Pattern borrowed from `VLA Eval/kosha-bench` (cloud box setup, 12 h self-stop, progress bar, run folders).

## Files
| File | What it does |
|---|---|
| `run_dream.py` | DreamZero adapter + command line: cameras -> DreamZero -> Piper targets. **Watch-only by default**; `--execute` moves the arm |
| `loop.py` | Per-arm chunk loop (sync or `--async`), splice + blend, logging, reconnect; both arms = one thread each |
| `safety.py` | World guard from the calibration: pinch point inside the arm's box, table floors, arms kept apart |
| `rig_config.py` | `--calib`: calibration -> CAN, cameras, stereo eye, base yaw, gripper, z floor, speed cap |
| `dz_client.py` | WebSocket + msgpack client (same wire format as upstream `eval_utils/policy_client.py`) |
| `retarget.py` | Franka FK, virtual Franka, Franka hand motion -> Piper flange targets, clamps (box, z floor, step, rotation) |
| `hw.py` | Cameras (video files / live / synthetic; stereo eye crop), Piper X via `pyAgxArm`, fake arm |
| `check_rig.py` | Read-only: snapshot every camera, read pose of each arm |
| `fake_server.py`, `test_all.py` | Local fake DreamZero + 19 tests with planted failures (`.venv/bin/python test_all.py`, ~25 s) |
| `cloud/` | `up.sh`, `setup_server.sh`, `serve.sh`, `tunnel.sh`, `fetch_dreams.sh`, `stop_self.sh` for a 2-GPU box |
| `sample_videos/` | DROID sample clips from the DreamZero repo, for an API check without the rig |

## Getting a server (pick one)
1. **NVIDIA's hosted API**: request access at the form linked in the DreamZero README
   (https://forms.gle/zCj5zjDvHsoeuMXU7). They send a host and port: use `--host H --port P`.
2. **Your own cloud box**: 2 GPUs with >= 80 GB each (H100/H200), CUDA 12.9 driver, 200 GB disk.
   Upstream reports ~3 s per chunk on H100 after a few minutes of warm-up.
   ```bash
   bash cloud/up.sh <ip> <ssh-port>
   ssh -p <ssh-port> root@<ip> 'bash /root/dz/cloud/setup_server.sh'   # 46 GB download + install
   ssh -p <ssh-port> root@<ip> 'bash /root/dz/cloud/serve.sh'
   bash cloud/tunnel.sh <ip> <ssh-port>                                 # leave open; server = localhost:8000
   ```
   The box stops itself 12 h after setup starts (safety timer), so copy dream videos out before then.
   **Both arms** need two servers. On a box with 4 such GPUs: `serve.sh 8000 0,1` and `serve.sh 8001 2,3`, then two
   tunnels: `tunnel.sh <ip> <ssh-port> 8000 8000` and `tunnel.sh <ip> <ssh-port> 8001 8001`. Untested.

## Running (on the PC wired to the Pipers)
The rig calibration (`piper_rig/CALIBRATION_RUNBOOK.md`, writes `~/piper_rig_data/calibration.json`) gives every
device and limit, so a live run needs only `--calib` and the arm. `--calib` with no path uses that default file.
```bash
.venv/bin/python run_dream.py --host localhost --port 8000 --source video --chunks 5          # 1. API check, no rig
.venv/bin/python piper_rig/rig_calib.py check                                                  # 2. calibration: 0 FAIL
.venv/bin/python run_dream.py --calib --arm right --source cams --robot piper \
    --prompt "pick up the red cup" --chunks 5                                                   # 3. watch only
# 4. same as 3 plus --execute: an Enter per chunk shows the planned motion first; Ctrl+C stops streaming
.venv/bin/python run_dream.py --calib --arm both --server-left localhost:8000 --server-right localhost:8001 \
    --source cams --robot piper --chunks 5                                                      # 5. both arms, watch only
# 6. async (inference while the arm moves): add --async --slowdown 4 (see "Async" below); with --execute also --no-confirm
bash cloud/fetch_dreams.sh <ip> <ssh-port>                                                       # 7. dreamed videos
```
Without a calibration file the old flags still work (one arm): `--ext0 --ext1 --wrist --can --base-yaw-deg ...`.
With `--calib`, explicit flags win for devices, but clamps only get stricter (z floor = max, speed and gripper = min).
Each run writes `runs/<time>/` (both arms: `runs/<time>/left/` and `right/` + one `summary.json`): `obs_NNN.jpg`
(what the model saw), `actions_NNN.npy` (24x8 Franka actions), `steps.jsonl` (every Piper target, clamps, guard
actions), `summary.json` (latency, ranges, clamps, guard counts, async stats, stop reason).

## Mapping and safety defaults
- Cameras: `--ext0/--ext1` play DROID's two side cameras, `--wrist` the driven arm's wrist camera. With `--calib` the
  rig's one external stereo camera gives both: ext0 = its calibrated eye, ext1 = its OTHER eye (a second view a few
  cm apart; DROID's two side cameras were far apart, so this is still a stand-in).
- Stereo cameras (OpenRobot ORB, 3840x1200 side by side): opened at the calibration's `stream` mode and cropped to one
  eye. If the driver delivers a frame that is not side-by-side (e.g. 640x480), the run stops at start-up instead of
  sending half a mono frame. Add `"fourcc": "MJPG"` / `"fps": 15` to a camera's `stream` block if USB bandwidth is short.
- Motion: Piper target = Piper start pose + 0.7 x (Franka hand displacement), world-frame rotation change; clamped to
  +-12 cm per axis, z >= 5 cm, 1 cm per step, 30 deg rotation; chunk played 2x slower than 15 Hz; `move_p` at 20 % speed.
- Gripper: DROID 0 = open, 1 = closed -> 70 mm .. 0 mm.
- World guard (`--calib` only, after the clamps above): the pinch point (flange + `tcp_m` along the approach axis) is
  clamped into the arm's `box_world_m`, lifted above the table floors, and the arm HOLDS if its gripper would come
  closer than `keep_apart_m` to the other arm's. A start pose outside these limits blocks `--execute`.
- The arm is never disabled by this code (that would drop it). The physical stop stays within reach.
- Both arms (`--arm both`): one thread per arm, each with its OWN DreamZero server and session. Checked in the
  DreamZero source: a new `session_id` resets the server's state (`socket_test_optimized_AR.py:256`), so the two
  arms cannot alternate on one server. Both see the same external camera, each its own wrist camera. An error on
  one arm stops both (the other holds its last target). `--execute` with both arms needs `--no-confirm`: do the first
  motion with one arm.

## Async (`--async`): our design, not upstream's
Upstream DreamZero (and openpi's DROID example) run synchronously: infer, play the chunk, infer again; the arm stands
still during each inference. With `--async` the next inference starts while the chunk is still playing, when the
steps left <= latency/step-time + `--trigger-margin`. The reply was computed from an observation d steps old, so its
first d rows are dropped, and the first `--blend-steps` rows are cross-faded from the old plan (no jump; the 1 cm step
limit still holds, tested). **Limit:** with one request in flight, async only helps when the latency is below half
a chunk's playing time. DreamZero ~3 s vs 24 steps x 2/15 s = 3.2 s at `--slowdown 2` breaks that (the arm would
starve and the run warns). Use `--slowdown 4` or more (chunk 6.4 s) with `--async`. Latency on our server is unmeasured.

## Known limits
- Zero-shot from Franka to Piper: different arm, gripper, and camera placement; the model also sees a Piper in the
  images. For real Piper skills, post-train (upstream: ~30 min of play data, `docs/DATASET_TO_GEAR_AND_TRAIN.md`, YAM example).
- Sync by default: the arm waits during each inference (~3 s on H100 per upstream); `--async` needs a larger slowdown.
- Not yet run against a real DreamZero server, a real Piper X, real ORB cameras or on the Jetson itself. Both-arm,
  async, stereo crop and the world guard are tested only against the fake server, fake arms and synthetic images.

## Jetson Orin NX
**Start here to continue:** `TODO.md` (every remaining step with its pass check) and `CLAUDE.md` (rules for Claude
Code; the skills it uses are in `.claude/skills/`).
Steps for the rig PC: `jetson/JETSON_STEPS.md`. `jetson/setup_jetson.sh` installs (no sudo) and runs
`jetson/verify_jetson.py` (8 stages: platform, packages, offline tests, CAN, arms read-only, cameras, server, one paid
inference with `--api`). `sdk_check.py` tests the pyAgxArm Piper X calls on a virtual CAN bus without hardware.
Tested here on x86_64 with Python 3.8 and 3.10; every dependency has aarch64 wheels for both (pip download check).

## Credits
`sample_videos/` are the DROID debug clips shipped in the DreamZero repo (Apache-2.0; DROID dataset, CC-BY 4.0).
