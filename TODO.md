# TODO: DreamZero-DROID on the bimanual Piper X (Jetson Orin NX)

Tick a box only when its **Done when** check passed, and note where the evidence is (log file or `runs/<time>/`).
`[L]` = laptop, `[J]` = Jetson, `[C]` = cloud GPU box. Exact commands for steps J0–J9 are in `jetson/JETSON_STEPS.md`.
Nothing before **E1** moves an arm.

## A. Laptop foundation (done 2026-12-03, x86_64)
- [x] A1 Offline loop tests: `.venv/bin/python test_all.py` → `19/19 loop cases passed` (2026-12-04; fake server: slow, drop+reconnect, error, bad shape, no server, corrupt video; calibration, guard, both arms, async)
- [x] A2 Piper X SDK on virtual CAN: `.venv/bin/python sdk_check.py` → `4/4 SDK checks passed`
- [x] A3 `jetson/verify_jetson.py` runs end to end → 13 PASS, 0 FAIL (CAN stage WARN/SKIP: no adapter, expected)
- [x] A4 Fresh `git clone` from GitHub + `bash jetson/setup_jetson.sh` → 13 PASS, 0 FAIL (proves the repo is self-contained)
- [x] A5 aarch64 wheels exist for every dependency on Python 3.8 and 3.10 (`pip download --only-binary`)
- [ ] A6 Make the repo private when ready (your call): `gh repo edit Badri1401/dream-sample --visibility private --accept-visibility-change-consequences`. After that the Jetson needs `gh auth login` before `git clone`.

## B. Get a DreamZero server (choose one)
- [ ] B1 **Hosted API**: request access (form in the DreamZero README). Done when: you have a HOST and PORT.
- [ ] B2 **or your own box**: 2 GPUs with >= 80 GB each, CUDA 12.9 driver, 200 GB disk; run `cloud/up.sh`, `setup_server.sh`, `serve.sh`, `tunnel.sh` (README). Done when `serve.sh` logs the server listening and `tunnel.sh` gives `localhost:8000`. **Untested:** the flash-attn build in `setup_server.sh`. The box stops itself 12 h after setup starts.

## C. Jetson bring-up (works without the API; do this now)
- [ ] J0 Clone to `~/dream_sample`. Done when: `git -C ~/dream_sample log --oneline -1` shows the latest commit.
- [ ] J1 Read-only look. Done when: `aarch64`, an `R35`/`R36` line, Python 3.8/3.10, user in group `video`.
- [ ] J2 `bash ~/dream_sample/jetson/setup_jetson.sh`. Done when: `PASS test_all.py 19/19` and `PASS sdk_check.py 4/4` **on the Jetson**.
- [ ] J3 `sudo apt install -y can-utils ethtool` (you run it).
- [ ] J4 Find both USB-CAN ports. Done when: two different `USB port:` values, left and right noted. **Risk:** JetPack kernel without `gs_usb` → stop, paste.
- [ ] J5 Put the two ports in `jetson/can_scripts/can_muti_activate.sh` as `can_left` / `can_right`.
- [ ] J6 `sudo bash .../can_muti_activate.sh`. Done when: `ip -br link | grep can` shows both UP (repeat after every reboot).
- [ ] J7 `verify_jetson.py --skip-tests --can can_left can_right --cams ...`. Done when: every arm and camera line PASS; you have written down which `/dev/video*` is left wrist, right wrist and external.
- [ ] J7b Test the e-stop and the arm's power-off by hand. Done when: you have seen the arm stop.

## C2. Rig calibration (shared with piper-claude-setup; ChArUco board)
- [ ] K1 `piper_rig/CALIBRATION_RUNBOOK.md` steps 0-12. Done when: `piper_rig/rig_calib.py check` says 0 FAIL.
  It also gives the camera devices (stable `/dev/v4l/by-path/...`) for J7/J9. `run_dream.py --calib` reads the file
  directly (CAN, cameras + stereo eye, base yaw, gripper, z floor, speed cap, world guard): no flags to copy.
- [ ] K2 Stereo mode check: `run_dream.py --calib --source cams` (watch only, 1 chunk) logs `camera modes as delivered`
  with 3840x1200 for all three cameras, and `runs/<time>/obs_000.jpg` shows ONE eye per camera (no doubled image).
  If it stops with `not a side-by-side stereo frame` → paste the line; try `"fourcc": "MJPG"` in the `stream` blocks.

## D. API, still watch-only
- [ ] J8 One paid call: `verify_jetson.py --skip-tests --host H --port P --api`. Done when: `PASS server metadata is DreamZero-DROID`, `PASS infer reply shape (24, 8)`, `PASS reset`.
- [ ] J9 Watch-only run, 5 chunks (`run_dream.py --calib --arm right --source cams --robot piper --chunks 5`, no `--execute`). Done when: `5/5`, a `runs/<time>/` folder with `summary.json`, and per-chunk latency written down (upstream claims ~3 s on H100; unmeasured here).

## E. Check the unverified assumptions (from the J9 run folder, before any motion)
- [ ] V1 **Start pose**: the first row of `actions_000.npy` is close to `FRANKA_HOME` in `retarget.py:22`. If far apart, the first targets jump: fix `FRANKA_HOME` first.
- [ ] V2 **Axes**: in `steps.jsonl`, the planned Piper target moves the way the dreamed video moves the hand (forward/left/up). If they are mirrored or rotated, first check `--base-yaw-deg` from `piper_rig/rig_calib.py dream` (measured in K1), then re-run J9.
- [ ] V3 **Gripper**: DROID 1 = closed is assumed (`README`, Mapping). Check that the gripper target closes when the dream grasps.
- [ ] V4 **Clamps**: `summary.json` ranges stay inside the 12 cm box, z >= 5 cm, <= 1 cm per step; note how often clamps fired (many clamps = mapping wrong, not model wrong). Also `summary.json` `guard` counts (world box / table / keep-apart) from the calibration.
- [ ] V5 **Firmware**: the SDK assumes `PiperFW.DEFAULT`. If J7 joint/pose readings looked odd, check the firmware version with AgileX tools.

## F. First motion (only after C, D, E all ticked; e-stop in hand, clear workspace)
- [ ] E1 One chunk with `--execute --chunks 1 --speed-percent 10` and the per-chunk Enter confirmation (do not pass `--no-confirm`). Done when: the arm moved only inside the box and stopped at chunk end.
- [ ] E2 Five chunks at default 20 %. Done when: no e-stop needed; `runs/<time>/` saved.
- [ ] E3 Write an evaluation protocol before judging the model: 3-5 tasks, >= 10 trials each, success rule, start poses, time limit (`.claude/skills/robot-learning-research`). Record failures and interventions.

## G. Both arms and async (code done 2026-12-04, fake-server tests only)
- [x] G1 code: `--arm both` with two servers (`--server-left/--server-right`); alternating on one server is impossible
  (a new session_id resets DreamZero, `socket_test_optimized_AR.py:256`). Tests `both_arms`, `both_one_server`, `both_right_fails`.
- [x] G2 code: `--async` (splice + blend, our design; upstream is synchronous). Tests `async_execute`, `async_slow_warns`.
- [ ] G1b Two real servers (4 x 80 GB GPUs: `serve.sh 8000 0,1`, `serve.sh 8001 2,3`, two tunnels). Done when:
  `--arm both` watch-only 5 chunks gives `left: done; right: done` and no `hold_keep_apart` in `summary.json`.
- [ ] G2b Async on the real server, watch only: `--async --slowdown 4`. Done when: no `slower than half a chunk`
  warning and `starved_steps` near 0 in `summary.json`. Only then with `--execute --no-confirm` (after F).
- [ ] G3b Both arms moving: only after F with each arm alone, and G1b. `--arm both --execute --no-confirm --chunks 1`.
## H. Later
- [ ] G3 Post-train on Piper data (upstream: ~30 min of play data, `docs/DATASET_TO_GEAR_AND_TRAIN.md`) if zero-shot is too rough.

## Rules while working through this
- You run every `sudo`, hardware and Jetson command; Claude gives steps (`operator-commands` skill) and diagnoses only from pasted output.
- Never call `disable()` on a Piper (drops the arm). `--execute` only after watch-only runs look sane.
