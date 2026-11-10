#!/usr/bin/env bash
# Every method under every profile, REPS times, interleaved so that slow drift spreads over all
# methods. Each run records interference (monitor.py). Run as root (sudo).
# Usage: sudo repeat.sh OUT SECONDS REPS CASES_FILE "PROFILES" ["ONCE_PROFILES"]
# ONCE_PROFILES run in the first repetition only.
set -eu
cd "$(dirname "$0")"
tag=$1 seconds=${2:-60} reps=${3:-3}
out=runs/$tag.jsonl
mapfile -t cases < <(grep -v '^#' "$4")
: >"$out"
for rep in $(seq "$reps"); do
  profiles=$5
  [ "$rep" = 1 ] && profiles="${6:-} $profiles"
  for profile in $profiles; do
    for c in "${cases[@]}"; do
      IFS='|' read -r method tx rx <<<"$c"
      name=${tag}_r${rep}_${method}_$profile
      python3 monitor.py --log "runs/$name.mon.jsonl" &
      mon=$!
      ./run_case.sh "$name" "$profile" "$seconds" "$tx" "$rx"
      kill "$mon"
      wait "$mon" 2>/dev/null || true
      python3 -c 'import json, sys
import analyze
s = analyze.summarize(sys.argv[1], sys.argv[2], 30)
mon = [json.loads(line) for line in open(sys.argv[3])]
s["interference"] = {
    "load1_max": max(m["load1"] for m in mon),
    "core_busy_max": max(max(m["core_busy"].values()) for m in mon),
    "enc_max": max(m["enc"] for m in mon), "dec_max": max(m["dec"] for m in mon),
    "gpu_max": max(m["gpu"] for m in mon)}
print(json.dumps({"case": sys.argv[4], "method": sys.argv[5], "profile": sys.argv[6],
                  "rep": int(sys.argv[7]), **s}))' \
        "runs/$name.tx.jsonl" "runs/$name.rx.jsonl" "runs/$name.mon.jsonl" \
        "$method $profile" "$method" "$profile" "$rep" >>"$out"
    done
  done
done
chown -R "$SUDO_UID:$SUDO_GID" runs
