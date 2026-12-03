#!/bin/bash
# Stop this machine (our own instance only) from inside. Disk content not in R2 may be lost.
# Vast: CONTAINER_ID + the injected CONTAINER_API_KEY, which can only act on this instance.
# RunPod: RUNPOD_POD_ID + RUNPOD_API_KEY.
LOG=/root/dz/stop.log
echo "$(date -Is) stop_self: ${1:-no reason given}" >> "$LOG"
# /root/dz/KEEP_ON holds the machine for later work: only the 12 h safety timer may stop it then.
if [ -f /root/dz/KEEP_ON ] && [ "${1:-}" != "12 h timer" ]; then
  echo "$(date -Is) stop_self: skipped, /root/dz/KEEP_ON is set" >> "$LOG"; exit 0
fi
# Vast puts its variables only in PID 1's environment, not in SSH sessions.
for v in CONTAINER_ID CONTAINER_API_KEY; do
  [ -n "${!v:-}" ] || export "$(tr '\0' '\n' < /proc/1/environ | grep "^$v=")" 2>/dev/null
done
if [ -n "${CONTAINER_ID:-}" ]; then
  uv tool run vastai --api-key "$CONTAINER_API_KEY" stop instance "$CONTAINER_ID" >> "$LOG" 2>&1
else
  curl -s -X POST -H "Authorization: Bearer $RUNPOD_API_KEY" -H "Content-Type: application/json" \
    -d '{"action":"stop"}' "https://api.runpod.io/v2/pods/$RUNPOD_POD_ID/action" >> "$LOG"
fi
