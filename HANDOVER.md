# Handover: dream_sample, 2026-12-03
> Current work is Claude Opus 5.5 on the Piper X: separate repo piper-claude-setup, local `claude_piper/HANDOVER.md`. Below: the paused DreamZero track.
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
