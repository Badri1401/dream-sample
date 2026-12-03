#!/bin/bash
# cloud/fetch_dreams.sh <ip> <ssh-port>: copy the server's dreamed videos (MP4) and its log to dream_sample/runs/server/.
set -euo pipefail
IP=$1 PORT=$2
DST="$(dirname "$0")/../runs/server"
mkdir -p "$DST"
rsync -a --info=progress2 -e "ssh -p $PORT" "root@$IP:/root/ckpt/real_world_eval_gen_*" "$DST/" || true
rsync -a -e "ssh -p $PORT" "root@$IP:/root/dz/server.log" "$DST/" || true
find "$DST" -name '*.mp4' -printf '%TY-%Tm-%Td %TH:%TM  %s bytes  %p\n' | sort | tail -20
