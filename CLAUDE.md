# dream_sample: rules for Claude Code (laptop or Jetson)

**Goal:** DreamZero-DROID (cloud server) zero-shot on one or both arms of the bimanual Piper X; client on a Jetson Orin NX.
Code complete and fake-tested (2026-12-04): `--calib`, stereo crop, world guard, `--arm both`, `--async`. Nothing has run on the rig.
Sibling repos, same rig + same `piper_rig/`: piper-claude-setup (Claude Opus 5.5, local `claude_piper/`, gitignored here)
and pi-sample (pi0.5-DROID, local `../pi_sample/`).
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
- Tests: `.venv/bin/python test_all.py` (19/19), `.venv/bin/python sdk_check.py` (4/4), `jetson/verify_jetson.py` (8 stages).
- Shared with pi-sample (keep IDENTICAL, `diff` them): `hw.py progress.py retarget.py safety.py loop.py rig_config.py
  sdk_check.py check_rig.py piper_rig/`. Model-specific: `run_dream.py dz_client.py fake_server.py test_all.py cloud/`.
- `--calib` reads `~/piper_rig_data/calibration.json`; `--arm both` = two servers; `--async` needs latency < half a chunk.

Skills for this repo live in `.claude/skills/`, and Claude Code loads them automatically when started in this folder.
