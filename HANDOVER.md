# Handover: dream_sample, 2026-12-04
## Update 2026-12-04 (later): client complete; pi-sample sibling built
- Done, fake-tested only (`test_all.py` 19/19, `sdk_check.py` 4/4, piper_rig selftests 9/9 + 11/11):
  `--calib` (reads `~/piper_rig_data/calibration.json`), stereo eye crop in `hw.LiveCams`, world guard `safety.py`,
  `--arm both` (two servers; a new session_id resets DreamZero, `socket_test_optimized_AR.py:256`), `--async`
  (our design; needs latency < half a chunk, so `--slowdown 4` with DreamZero's ~3 s).
- Shared with `../pi_sample` (pi05_droid), byte-identical: `loop.py safety.py rig_config.py retarget.py hw.py progress.py
  sdk_check.py check_rig.py piper_rig/`.
- Next: TODO C/K on the Jetson (calibration first), then B/D/E/F. Nothing has touched the real rig.

> Current work is Claude Opus 5.5 on the Piper X: separate repo piper-claude-setup, local `claude_piper/HANDOVER.md`. Below: the paused DreamZero track.
## Update 2026-12-04: shared rig calibration `piper_rig/` (same folder in dream-sample and piper-claude-setup)
- **What:** one calibration of the rig (`~/piper_rig_data/calibration.json` on the rig PC), used by every controller.
  Run it with `piper_rig/CALIBRATION_RUNBOOK.md` (terminals T1-T3, steps 0-13, pass limits, failure branches).
- **Board:** read off its label (`piper_rig/board_photo.jpg`): ChArUco 9x12, 30 mm squares, 22 mm markers, DICT_5X5_100,
  legacy=False. The photo gives 88/88 corners; legacy=True finds 0.
- **Fills:**
  - camera devices (by-path), USB ports, firmware;
  - K/D of all 3 cameras;
  - wrist camera on each flange (hand-eye);
  - base xyz/yaw, table, external camera pose;
  - tcp_m, approach/jaw axes (pivot on a board corner);
  - touch-vs-camera gate.

  Then it generates claude `rig.json`, the `run_dream.py` flags and the pi0.5 (ALOHA layout) keys.
- **Tests (laptop, OpenCV 5.1.0):** `piper_rig/selftest_calib.py` 11/11, `piper_rig/rig_calib.py selftest` 9/9,
  `test_claude.py` 11/11. **Not run on the rig yet.**
- **Open:**
  - "Proposed" pass limits (5 mm spread, 10 mm touch, 1 px) are not agreed.
  - The proposed boxes need your check.
  - `hw.LiveCams` still reads 640x480 with no eye crop.
  - The jog (`capture.py --move`) is the first `move_p` on the real arm.
- **Next:** runbook step 0 on the Jetson; paste each `solve.py` output.

## Goal
DreamZero-DROID (14B, cloud server) driving one arm of the bimanual Piper X; client on a Jetson Orin NX.
## Done so far (verified on the x86_64 laptop)
- `test_all.py` 8/8, `sdk_check.py` 4/4, `jetson/verify_jetson.py` 13 PASS / 0 FAIL.
- Fresh `git clone` from GitHub + `jetson/setup_jetson.sh` → 13 PASS / 0 FAIL (the repo is self-contained).
## Decisions and why
- One Piper arm only: the model is single-arm Franka, and a server keeps one session.
- Retarget hand displacement x0.7 with clamps (12 cm box, z >= 5 cm, 1 cm/step, 30 deg, 2x slowdown, 20 % speed): zero-shot, so motion is kept small.
- SDK `pyAgxArm` (Piper X), pinned; never `disable()`.
## Not verified
Real DreamZero server or API, a real Piper X, the Jetson itself, `gs_usb` in the JetPack kernel, `cloud/setup_server.sh`,
Piper base axes, DROID gripper 1 = closed, `FRANKA_HOME` as the start pose. Checks for these: `TODO.md` sections D and E.
## Exact next step
On the Jetson: `TODO.md` C (J0-J7, no API needed); paste the output to Claude. Then B (server access) → D → E → F.
