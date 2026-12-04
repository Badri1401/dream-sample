#!/bin/bash
# cloud/serve.sh [port] [gpus]: start the DreamZero-DROID WebSocket server ON the GPU machine (upstream README command).
# Both arms need TWO servers (a server keeps one session). On a 4-GPU box: serve.sh 8000 0,1 ; serve.sh 8001 2,3
# Listens on all interfaces of the box, but reach it through an SSH tunnel (cloud/tunnel.sh): no port is opened.
# Log: /root/dz/server.log (port 8000) or /root/dz/server_<port>.log. Ready when the log says the server is listening; first inferences warm up for minutes.
set -euo pipefail
PORT=${1:-8000}
GPUS=${2:-$(seq -s, 0 $(( $(nvidia-smi -L | wc -l) - 1 )))}
NGPU=$(echo "$GPUS" | tr ',' '\n' | wc -l)
LOGF=/root/dz/server.log; [ "$PORT" = 8000 ] || LOGF=/root/dz/server_$PORT.log
. /root/dzvenv/bin/activate
cd /root/dreamzero
nohup env CUDA_VISIBLE_DEVICES="$GPUS" python -m torch.distributed.run --standalone --nproc_per_node="$NGPU" \
  socket_test_optimized_AR.py --port "$PORT" --enable-dit-cache --model-path /root/ckpt/DreamZero-DROID \
  > "$LOGF" 2>&1 &
echo $! > /root/dz/server_$PORT.pid
echo "server starting on GPUs $GPUS, port $PORT, pid $!; follow: tail -f $LOGF"
echo "dream videos land in /root/ckpt/real_world_eval_gen_<date>_0/DreamZero-DROID/ (written on each client reset)"
