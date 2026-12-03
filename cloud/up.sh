#!/bin/bash
# cloud/up.sh <ip> <ssh-port>: copy cloud/ scripts to the GPU box (/root/dz/cloud). No keys are needed: the checkpoint is public.
set -euo pipefail
IP=$1 PORT=$2
cd "$(dirname "$0")"
SSH=(ssh -o StrictHostKeyChecking=accept-new -o ConnectTimeout=15 -p "$PORT" "root@$IP")
"${SSH[@]}" 'mkdir -p /root/dz/cloud'
tar czf - setup_server.sh serve.sh stop_self.sh | "${SSH[@]}" 'tar xzf - -C /root/dz/cloud'
echo "up: scripts on $IP:$PORT in /root/dz/cloud"
