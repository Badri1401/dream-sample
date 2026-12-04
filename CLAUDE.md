# dream_sample: rules for Claude Code (laptop or Jetson)

**Current goal (2026-12-03):** Claude Opus 5.5 (effort high) drives the bimanual Piper X in the SEPARATE repo
piper-claude-setup, checked out locally at `claude_piper/` (gitignored here; own git, CLAUDE.md, HANDOVER.md, TODO.md). This repo's DreamZero work is paused.
**Earlier goal:** run DreamZero-DROID (cloud server) zero-shot on one arm of the rig; client on a Jetson Orin NX.
**Next step:** the first unticked box in `TODO.md`. Context from the last session: `HANDOVER.md` (if present).

## Rules
- Rig calibration: `piper_rig/` (identical in both repos: change both, `diff -r` them). Runbook: `piper_rig/CALIBRATION_RUNBOOK.md`.
- The user runs all `sudo`, hardware (arms, CAN, cameras) and other-machine commands. Give numbered steps with the
  `operator-commands` skill; diagnose only from pasted output. Never claim a result the user has not pasted.
- Safety: never call `disable()` on a Piper (it drops the arm). Watch-only first; `--execute` only after TODO section E
  is ticked, with the e-stop in reach. Do not loosen the clamps (`--box-cm`, `--z-min-cm`, `--max-step-cm`) without asking.
- Every script that can run longer than a few seconds shows a live progress bar (`progress.py`).
- Before saying "done", run a short `brutal-review` pass: what is wrong, unverified, missing.
- Label facts verified / inferred / unknown (`evidence-grounding`). Plan multi-step hardware work first (`planning-before-execution`).
- On the Jetson, check `free -h` before heavy jobs: RAM is shared with the GPU.
- At the end of a session, write `HANDOVER.md` (`session-handover` skill) and tick `TODO.md`.

## Key facts (verified on the laptop, 2026-12-03)
- Model output: (24, 8) = 7 Franka joint positions + gripper, 15 Hz. Retargeted by Franka FK onto one Piper (`retarget.py`).
- Piper X SDK: `pyAgxArm` pinned in `requirements.txt`. DreamZero repo pinned in `cloud/setup_server.sh`.
- `websockets` < 14 (Python 3.8, JetPack 5) has no ping arguments; `dz_client.connect` falls back.
- Tests: `.venv/bin/python test_all.py` (8/8), `.venv/bin/python sdk_check.py` (4/4), `jetson/verify_jetson.py` (8 stages).

Skills for this repo live in `.claude/skills/`, and Claude Code loads them automatically when started in this folder.
