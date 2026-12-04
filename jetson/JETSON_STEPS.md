# Jetson Orin NX: setup and verification steps (you run these)

`[LAPTOP]` = this laptop, `[JETSON]` = the Orin NX wired to both Piper X arms. Replace `jetson@JETSON_IP` with the
Jetson's user and address. Nothing here moves an arm. Arms powered on, e-stop within reach, from step 7.

**Step 0 — get the code on Jetson** `[JETSON]`
```bash
git clone https://github.com/Badri1401/dream-sample.git ~/dream_sample
```
Expected: `Cloning into '/home/<you>/dream_sample'...` and no error. Later updates: `git -C ~/dream_sample pull`.
If instead you see `Repository not found` → repo is private now → run `gh auth login` on the Jetson first (or use the
rsync fallback from the laptop: `rsync -a --exclude .venv --exclude runs <laptop dream_sample>/ jetson@JETSON_IP:~/dream_sample/`).

**Step 1 — read-only look at Jetson** `[JETSON]`
```bash
uname -m; head -1 /etc/nv_tegra_release; python3 -V; lsmod | grep -c gs_usb; ip -br link | grep -i can; ls /dev/video*; groups
```
Expected: `aarch64`, an `# R35` (JetPack 5) or `# R36` (JetPack 6) line, `Python 3.8` or `3.10`, groups include `video`.
If instead you see `0` for gs_usb → module not loaded yet → fine until step 5.

**Step 2 — install client, offline tests** `[JETSON]` (2-5 min; no sudo)
```bash
bash ~/dream_sample/jetson/setup_jetson.sh
```
Expected near the end: `PASS  test_all.py  19/19 loop cases passed` and `PASS  sdk_check.py  4/4 SDK checks passed`.
Stage 4 `WARN gs_usb kernel module loaded` / `SKIP CAN interfaces present` is expected here (CAN not up yet).
Last line: `{'PASS': 13, ... 'FAIL': 0 ...}`.
If instead you see a pip error for one package → stop and paste the last 30 lines.

**Step 3 — install CAN tools (sudo)** `[JETSON]` — changes: installs apt packages `can-utils`, `ethtool`.
```bash
sudo apt update && sudo apt install -y can-utils ethtool
```
Expected: `can-utils is already the newest version` or `Setting up can-utils`.

**Step 4 — find each USB-CAN port** `[JETSON]` — plug in ONLY the left arm's USB-CAN adapter, run, note the `USB port`
value (e.g. `3-1.4:1.0`); then plug in the right one too and run again, note the new value.
```bash
bash ~/dream_sample/jetson/can_scripts/find_all_can_port.sh
```
Expected: one line per adapter with `USB port: x-x.x:1.0`.
If instead you see no adapter → `sudo modprobe gs_usb` (own step, loads a kernel module), rerun; if modprobe says
`Module gs_usb not found` → this JetPack kernel lacks it → stop and paste.

**Step 5 — name the two ports** `[JETSON]` — edit `~/dream_sample/jetson/can_scripts/can_muti_activate.sh`: replace the
`USB_PORTS[...]` lines with exactly two (your values from step 4):
```bash
USB_PORTS["<left port>"]="can_left:1000000"
USB_PORTS["<right port>"]="can_right:1000000"
```

**Step 6 — bring both CAN links up (sudo)** `[JETSON]` — changes: renames the two CAN interfaces, sets 1 Mbit/s, links up.
```bash
sudo bash ~/dream_sample/jetson/can_scripts/can_muti_activate.sh
```
Expected: `ip -br link | grep can` then shows `can_left` and `can_right` UP. Not persistent: repeat after each reboot.

**Step 7 — arms + cameras read-only** `[JETSON]` (arms powered; ~20 s; use the /dev/video nodes from step 1)
```bash
cd ~/dream_sample && .venv/bin/python jetson/verify_jetson.py --skip-tests --can can_left can_right --cams /dev/video0 /dev/video2 /dev/video4
```
Expected: `PASS can_left bitrate 1 Mbit/s`, `PASS can_left traffic`, `PASS can_left flange pose ...`,
`PASS can_left joints inside Piper X ranges`, same for can_right; each camera `PASS frames` + `PASS colour`.
Then open `runs/jetson_check/cam_video*.jpg` and note which node is the left-wrist, right-wrist and external view.
If instead you see `FAIL ... no flange pose feedback` → arm off, wrong adapter or CAN-H/L swapped → paste.

**Step 8 — DreamZero API, one paid call** `[JETSON]` (after you have API access; HOST/PORT from the provider)
```bash
cd ~/dream_sample && .venv/bin/python jetson/verify_jetson.py --skip-tests --host HOST --port PORT --api
```
Expected: `PASS server metadata is DreamZero-DROID`, `PASS infer reply shape (24, 8)`, `PASS reset reset successful`.
First call can take minutes (server warm-up).

**Step 9 — first watch-only run (arm does not move)** `[JETSON]` (after the rig calibration, TODO K1: `piper_rig/rig_calib.py check` 0 FAIL)
```bash
cd ~/dream_sample && .venv/bin/python run_dream.py --calib --arm right --host HOST --port PORT --source cams --robot piper --prompt "pick up the cup" --chunks 5
```
Expected: `camera modes as delivered: {... '3840x1200' ...}`, progress bar to `5/5`, then
`right: stop done | 5 chunks | latency [...]` and a `runs/<time>/` folder.
If instead you see `not a side-by-side stereo frame` → the camera came up in another mode → paste the line.
Without a calibration yet: `--ext0 /dev/videoA --ext1 /dev/videoB --wrist /dev/videoC --can can_right` instead of `--calib`.

Paste the output of steps 1, 2, 7, 8 and 9 (and `runs/<time>/summary.json`). `--execute` (arm moves) only after that.
