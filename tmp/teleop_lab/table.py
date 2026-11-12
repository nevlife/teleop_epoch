#!/usr/bin/env python3
"""Prints one row per case from a summary file written by baseline.sh."""

import json
import sys

COLS = [
    'case',
    'shown_pct',
    'late_200ms_pct',
    'p50',
    'p95',
    'p99',
    'max',
    'freeze_pct',
    'longest_freeze_ms',
]
print(' | '.join(COLS))
for line in open(sys.argv[1]):
    s = json.loads(line)
    lat = s['latency_ms']
    row = [
        s['case'],
        s['shown_pct'],
        s['late_200ms_pct'],
        lat['p50'],
        lat['p95'],
        lat['p99'],
        lat['max'],
        s['freeze_pct'],
        s['longest_freeze_ms'],
    ]
    print(' | '.join(str(v) for v in row))
