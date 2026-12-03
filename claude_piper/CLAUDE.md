# claude_piper: rules for Claude Code

**Goal:** Claude Opus 5.5 (effort high) drives the bimanual Piper X; first real run 2026-12-03.
**Next step:** first unticked box in `TODO.md`. Context: `HANDOVER.md`. Usage: `README.md`.

- The parent `dream_sample/CLAUDE.md` rules apply (user runs sudo/hardware; never `disable()`; progress bars; brutal-review).
- Use this folder's `.venv` (`bash jetson/setup.sh`), not `../.venv`.
- Do not loosen the safety limits in `rig.py` / `rig.json` (box, keep-apart, table heights, step size) without asking.
- After any code change: `.venv/bin/python test_claude.py` must say 11/11 (or more) before committing.
