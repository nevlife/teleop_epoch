#!/usr/bin/env python3
"""Median and spread per method and profile from a repeat.sh summary file, as a Markdown table.
Runs whose interference exceeds the limits are listed and left out of the medians."""

import argparse
import json
import statistics
from collections import defaultdict

LOAD_LIMIT = 6.0


def main():
    p = argparse.ArgumentParser()
    p.add_argument('summary')
    args = p.parse_args()
    runs = [json.loads(line) for line in open(args.summary)]
    noisy = [r for r in runs if r.get('interference', {}).get('load1_max', 0) > LOAD_LIMIT]
    groups = defaultdict(list)
    for r in runs:
        if r not in noisy:
            groups[(r['profile'], r['method'])].append(r)

    def cell(values, fmt):
        if not values:
            return '-'
        med = statistics.median(values)
        if len(values) == 1:
            return fmt.format(med)
        return f'{fmt.format(med)} ({fmt.format(min(values))}~{fmt.format(max(values))})'

    order = list(dict.fromkeys(r['method'] for r in runs))
    for profile in dict.fromkeys(r['profile'] for r in runs):
        print(f'\n### {profile}\n')
        print('| method | n | shown % | late >200 ms % | p99 ms | longest freeze ms |')
        print('| --- | --- | --- | --- | --- | --- |')
        for method in order:
            g = groups.get((profile, method), [])
            if not g:
                continue
            p99 = [r['latency_ms']['p99'] for r in g if r['latency_ms']['p99'] is not None]
            print(
                f'| {method} | {len(g)} | {cell([r["shown_pct"] for r in g], "{:.1f}")} | '
                f'{cell([r["late_200ms_pct"] for r in g], "{:.1f}")} | {cell(p99, "{:.0f}")} | '
                f'{cell([r["longest_freeze_ms"] for r in g], "{:.0f}")} |'
            )
    if noisy:
        print(f'\nLeft out (load above {LOAD_LIMIT}):')
        for r in noisy:
            print(f'- {r["case"]} rep {r["rep"]}: {r["interference"]}')


if __name__ == '__main__':
    main()
