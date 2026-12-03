#!/bin/bash
# cloud/serve.sh [port]: start the DreamZero-DROID WebSocket server ON the GPU machine (upstream README command).
# Listens on all interfaces of the box, but reach it through an SSH tunnel (cloud/tunnel.sh): no port is opened.
# Log: /root/dz/server.log. Ready when the log says the server is listening; first inferences warm up for minutes.
set -euo pipefail
PORT=${1:-8000}
NGPU=$(nvidia-smi -L | wc -l)
. /root/dzvenv/bin/activate
cd /root/dreamzero
GPUS=$(seq -s, 0 $((NGPU - 1)))
nohup env CUDA_VISIBLE_DEVICES="$GPUS" python -m torch.distributed.run --standalone --nproc_per_node="$NGPU" \
  socket_test_optimized_AR.py --port "$PORT" --enable-dit-cache --model-path /root/ckpt/DreamZero-DROID \
  > /root/dz/server.log 2>&1 &
echo $! > /root/dz/server.pid
echo "server starting on $NGPU GPUs, port $PORT, pid $(cat /root/dz/server.pid); follow: tail -f /root/dz/server.log"
echo "dream videos land in /root/ckpt/real_world_eval_gen_<date>_0/DreamZero-DROID/ (written on each client reset)"
