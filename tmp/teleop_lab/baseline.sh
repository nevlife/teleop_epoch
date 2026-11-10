#!/usr/bin/env bash
# Baseline: the rover's current settings (fixed 2 Mbit/s H.264, GOP 60, no feedback) over UDP/RTP
# and over TCP, under every profile. Run as root (sudo). Summaries go to runs/baseline.jsonl.
set -eu
cd "$(dirname "$0")"
seconds=${1:-60}
: >runs/baseline.jsonl
for profile in clean wifi_good wifi_edge lte_handover; do
  for transport in udp tcp; do
    name=base_${transport}_$profile
    ./run_case.sh "$name" "$profile" "$seconds" "--transport $transport" "--transport $transport"
    python3 -c 'import json, sys
import analyze
s = analyze.summarize(sys.argv[1], sys.argv[2], 30)
print(json.dumps({"case": sys.argv[3], **s}))' \
      "runs/$name.tx.jsonl" "runs/$name.rx.jsonl" "$name" >>runs/baseline.jsonl
  done
done
chown "$SUDO_UID:$SUDO_GID" runs/baseline.jsonl
