# dream_sample: DreamZero-DROID on the bimanual Piper X rig

**Calibration (shared with the other repo):** `piper_rig/` - one calibration file for the rig, whatever software drives it. Run it with `piper_rig/CALIBRATION_RUNBOOK.md`. The folder is identical in dream-sample and piper-claude-setup.

> **Now in use (2026-12-03):** Claude Opus 5.5 (effort high) drives both Piper X arms, in the separate repo
> [piper-claude-setup](https://github.com/Badri1401/piper-claude-setup). The DreamZero client below is paused.

DreamZero ([paper](https://arxiv.org/abs/2602.15922), [code](https://github.com/dreamzero0/dreamzero)) is a 14B
world-action model: from 3 camera views + a sentence it "dreams" the next video frames and a chunk of actions.
The released policy checkpoint, **DreamZero-DROID**, was trained on one Franka arm (DROID data). It has never seen a Piper.

This folder sends the Piper cameras to a DreamZero server in the cloud, takes the Franka joint actions it returns,
turns them into hand motion with Franka kinematics, and replays that motion on **one** Piper arm (the other holds still).
It is a zero-shot cross-embodiment sample, not a tuned Piper policy: expect rough behaviour.
Pattern borrowed from `VLA Eval/kosha-bench` (cloud box setup, 12 h self-stop, progress bar, run folders).

## Files
| File | What it does |
|---|---|
| `run_dream.py` | Main loop: cameras -> DreamZero -> Piper targets. **Watch-only by default**; `--execute` moves the arm |
| `dz_client.py` | WebSocket + msgpack client (same wire format as upstream `eval_utils/policy_client.py`) |
| `retarget.py` | Franka FK, virtual Franka, Franka hand motion -> Piper flange targets, clamps (box, z floor, step, rotation) |
| `hw.py` | Cameras (video files / live / synthetic), Piper X via `pyAgxArm`, fake arm |
| `check_rig.py` | Read-only: snapshot every camera, read pose of each arm |
| `fake_server.py`, `test_all.py` | Local fake DreamZero + tests with planted failures (`.venv/bin/python test_all.py`, ~20 s) |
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

## Running (on the PC wired to the Pipers)
```bash
.venv/bin/python run_dream.py --host localhost --port 8000 --source video --chunks 5          # 1. API check, no rig
.venv/bin/python check_rig.py --can can_left can_right                                         # 2. cameras + arms, read-only
.venv/bin/python run_dream.py --source cams --ext0 /dev/videoA --ext1 /dev/videoB \
    --wrist /dev/videoC --robot piper --can can_right --prompt "pick up the red cup" --chunks 5   # 3. watch only
# 4. same as 3 plus --execute: an Enter per chunk shows the planned motion first; Ctrl+C stops streaming
bash cloud/fetch_dreams.sh <ip> <ssh-port>                                                       # 5. dreamed videos
```
Each run writes `runs/<time>/`: `obs_NNN.jpg` (what the model saw), `actions_NNN.npy` (24x8 Franka actions),
`steps.jsonl` (every Piper target, clamps), `summary.json` (latency, ranges, stop reason).

## Mapping and safety defaults
- Cameras: `--ext0/--ext1` play DROID's two side cameras, `--wrist` the driven arm's wrist camera. One external camera
  is allowed (it is sent twice).
- Motion: Piper target = Piper start pose + 0.7 x (Franka hand displacement), world-frame rotation change; clamped to
  +-12 cm per axis, z >= 5 cm, 1 cm per step, 30 deg rotation; chunk played 2x slower than 15 Hz; `move_p` at 20 % speed.
- Gripper: DROID 0 = open, 1 = closed -> 70 mm .. 0 mm.
- The arm is never disabled by this code (that would drop it). The physical stop stays within reach.
- Both arms at once: one DreamZero server keeps one session, so running two arms needs two servers.

## Known limits
- Zero-shot from Franka to Piper: different arm, gripper, and camera placement; the model also sees a Piper in the
  images. For real Piper skills, post-train (upstream: ~30 min of play data, `docs/DATASET_TO_GEAR_AND_TRAIN.md`, YAM example).
- Synchronous: the arm waits during each inference (~3 s on H100), upstream uses async chunk smoothing.
- Not yet run against a real DreamZero server, a real Piper X or on the Jetson itself.

## Jetson Orin NX
**Start here to continue:** `TODO.md` (every remaining step with its pass check) and `CLAUDE.md` (rules for Claude
Code; the skills it uses are in `.claude/skills/`).
Steps for the rig PC: `jetson/JETSON_STEPS.md`. `jetson/setup_jetson.sh` installs (no sudo) and runs
`jetson/verify_jetson.py` (8 stages: platform, packages, offline tests, CAN, arms read-only, cameras, server, one paid
inference with `--api`). `sdk_check.py` tests the pyAgxArm Piper X calls on a virtual CAN bus without hardware.
Tested here on x86_64 with Python 3.8 and 3.10; every dependency has aarch64 wheels for both (pip download check).

## Credits
`sample_videos/` are the DROID debug clips shipped in the DreamZero repo (Apache-2.0; DROID dataset, CC-BY 4.0).
