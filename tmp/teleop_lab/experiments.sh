#!/usr/bin/env bash
# Every method under every profile. Run as root (sudo). Summaries go to runs/OUT.jsonl.
# Usage: sudo experiments.sh OUT SECONDS
set -eu
cd "$(dirname "$0")"
out=runs/$1.jsonl
seconds=${2:-60}
# name | sender args | receiver args
cases=(
  "udp|--transport udp|--transport udp"
  "tcp|--transport tcp|--transport tcp"
  "rtp_nack_pli|--transport rtp|--transport rtp --jitter-ms 100"
  "rtp_nack_pli_rate|--transport rtp --adapt|--transport rtp --jitter-ms 100"
  "rtp_nack_pli_rate_fec|--transport rtp --adapt --fec 20|--transport rtp --jitter-ms 100 --fec"
  "rtp_nack_pli_gcc|--transport rtp --gcc|--transport rtp --jitter-ms 100"
  "rtp_nack_pli_gcc_fec|--transport rtp --gcc --fec 20|--transport rtp --jitter-ms 100 --fec"
  "rtp_nack_pli_gcc_infgop|--transport rtp --gcc --gop -1|--transport rtp --jitter-ms 100"
  "tcp_drop|--transport tcp --tcp-queue-ms 100|--transport tcp"
  "tcp_drop_rate|--transport tcp --tcp-queue-ms 100 --adapt|--transport tcp"
)
: >"$out"
for profile in clean wifi_good wifi_edge lte_handover; do
  for c in "${cases[@]}"; do
    IFS='|' read -r method tx rx <<<"$c"
    name=$1_${method}_$profile
    ./run_case.sh "$name" "$profile" "$seconds" "$tx" "$rx"
    python3 -c 'import json, sys
import analyze
s = analyze.summarize(sys.argv[1], sys.argv[2], 30)
print(json.dumps({"case": sys.argv[3], **s}))' \
      "runs/$name.tx.jsonl" "runs/$name.rx.jsonl" "${method} ${profile}" >>"$out"
  done
done
chown "$SUDO_UID:$SUDO_GID" "$out"
