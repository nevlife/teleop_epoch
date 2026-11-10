#!/usr/bin/env bash
# Applies a network profile from profiles/NAME: lines of "SECONDS up|down NETEM ARGS", replayed
# in order and looped until the run ends. A line at second 0 sets the starting state.
set -eu
cd "$(dirname "$0")"
file=profiles/$1
end=$(($(date +%s) + $2 + 6))
while [ "$(date +%s)" -lt "$end" ]; do
  last=0
  while read -r at dir rest; do
    case $at in "#"* | "") continue ;; esac
    sleep "$(echo "$at - $last" | bc)"
    last=$at
    ./netlab.sh shape "$dir" "$rest"
  done <"$file"
  [ "$last" = 0 ] && exec sleep $(($2 + 6))
done
