#!/bin/bash
# cloud/tunnel.sh <ip> <ssh-port> [local-port] [remote-port]: forward localhost:<local> to the DreamZero server.
# Run on the machine that runs run_dream.py (the PC wired to the Pipers). Keep it open; Ctrl+C closes it.
set -euo pipefail
IP=$1 PORT=$2 L=${3:-8000} R=${4:-8000}
echo "tunnel localhost:$L -> $IP:$R (DreamZero). Now: python run_dream.py --host localhost --port $L ..."
exec ssh -N -o ServerAliveInterval=30 -o ExitOnForwardFailure=yes -L "$L:localhost:$R" -p "$PORT" "root@$IP"
