#!/bin/bash
# cloud/setup_server.sh: run ON the GPU machine (2+ GPUs, >= 80 GB each, driver for CUDA 12.9+, 200 GB disk).
# Installs DreamZero (pinned commit) + downloads DreamZero-DROID (46 GB, public). Log: /root/dz/setup.log
# Arms a 12 h self-stop timer first (copied from kosha-bench/runpod/setup.sh) so a forgotten box stops billing.
set -uo pipefail
DZ_COMMIT=ab790c198fbce33503358efbbd4187ce9a89adf3   # dreamzero0/dreamzero main on 2026-04-19, the code this client was written against
mkdir -p /root/dz /root/ckpt
LOG=/root/dz/setup.log
exec > >(tee -a "$LOG") 2>&1
T0=$(date +%s)
step() { echo "$(date -Is) [$(( $(date +%s) - T0 ))s] $*"; }
fail() { step "FAILED: $*"; exit 1; }
step "start gpus: $(nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader | paste -sd';')"
NGPU=$(nvidia-smi -L | wc -l); [ "$NGPU" -ge 2 ] || fail "DreamZero needs >= 2 GPUs, found $NGPU"

[ -f /root/dz/timer.pid ] && kill "$(cat /root/dz/timer.pid)" 2>/dev/null
nohup bash -c 'sleep 12h; bash /root/dz/cloud/stop_self.sh "12 h timer"' >/dev/null 2>&1 &
echo $! > /root/dz/timer.pid
step "12 h stop timer armed"

apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends git ffmpeg >/dev/null || fail apt
command -v uv >/dev/null || pip install -q uv || fail uv
export UV_CACHE_DIR=/root/.cache/uv UV_HTTP_TIMEOUT=300

# Checkpoint download in parallel with the install (hf shows its own progress bars in the log)
(uv tool run --from huggingface_hub hf download GEAR-Dreams/DreamZero-DROID --repo-type model \
   --local-dir /root/ckpt/DreamZero-DROID --exclude "tensorrt/*" > /root/dz/download.log 2>&1 \
   && echo ok > /root/dz/download.done || echo fail > /root/dz/download.done) &
DL=$!
step "checkpoint download started (pid $DL, log /root/dz/download.log)"

[ -d /root/dreamzero/.git ] || git clone -q https://github.com/dreamzero0/dreamzero.git /root/dreamzero || fail clone
git -C /root/dreamzero fetch -q --depth 1 origin "$DZ_COMMIT" 2>/dev/null; git -C /root/dreamzero checkout -q "$DZ_COMMIT" || fail checkout
uv venv -q --clear --python 3.11 /root/dzvenv || fail venv
. /root/dzvenv/bin/activate
step "pip install -e dreamzero (torch 2.8 cu129)"
uv pip install -q -e /root/dreamzero --extra-index-url https://download.pytorch.org/whl/cu129 \
  --index-strategy unsafe-best-match || fail "pip install"
step "flash-attn (compiles if no wheel matches: can take 20-60 min)"
uv pip install -q ninja packaging psutil
MAX_JOBS=$(( $(nproc) < 16 ? $(nproc) : 16 )) uv pip install -q --no-build-isolation flash-attn || fail flash-attn
python -c "import torch, flash_attn; print('torch', torch.__version__, 'cuda', torch.version.cuda, 'gpus', torch.cuda.device_count(), 'flash_attn', flash_attn.__version__)" || fail "import check"

step "waiting for checkpoint download"
while [ ! -f /root/dz/download.done ]; do
  printf '\r\033[K  checkpoint %s / ~46 GB' "$(du -sh /root/ckpt/DreamZero-DROID 2>/dev/null | cut -f1)"; sleep 5
done; echo
[ "$(cat /root/dz/download.done)" = ok ] || fail "download (see /root/dz/download.log)"
step "setup done in $(( $(date +%s) - T0 ))s: start the server with  bash /root/dz/cloud/serve.sh"
