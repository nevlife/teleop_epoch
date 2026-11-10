#!/usr/bin/env bash
# Runs one sender/receiver pair inside the lab under one network profile. Run as root (sudo).
# Usage: sudo run_case.sh NAME PROFILE SECONDS "SENDER ARGS" "RECEIVER ARGS"
set -eu
cd "$(dirname "$0")"
name=$1 profile=$2 seconds=$3 tx_args=$4 rx_args=$5
mkdir -p runs
./netlab.sh down
./netlab.sh up
# Resolve ARP before the run: the first keyframe would otherwise be dropped while it is pending.
ip netns exec veh ping -c 1 -W 1 10.77.0.2 >/dev/null
./profile.sh "$profile" "$seconds" &
shaper=$!
# shellcheck disable=SC2086
./netlab.sh run op taskset -c 22,23 python3 -s receiver.py --log "runs/$name.rx.jsonl" \
  --seconds "$((seconds + 30))" $rx_args >"runs/$name.rx.out" 2>&1 &
receiver=$!
# Start the sender only once the receiver listens and has had time to reach PLAYING.
for _ in $(seq 50); do
  ip netns exec op ss -Huln 'sport = :5000' | grep -q . && break
  ip netns exec op ss -Htln 'sport = :5000' | grep -q . && break
  sleep 0.2
done
sleep 1
# shellcheck disable=SC2086
./netlab.sh run veh taskset -c 20,21 python3 -s sender.py --clip clips/campus.i420 \
  --log "runs/$name.tx.jsonl" --seconds "$seconds" $tx_args >"runs/$name.tx.out" 2>&1 || true
wait "$receiver" || true
kill "$shaper" 2>/dev/null || true
wait "$shaper" 2>/dev/null || true
chown -R "$SUDO_UID:$SUDO_GID" runs
