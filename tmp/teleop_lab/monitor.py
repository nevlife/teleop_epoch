#!/usr/bin/env python3
"""Samples interference once a second: load, busy share of the measurement cores, GPU codec use."""

import argparse
import json
import subprocess
import time

CORES = [20, 21, 22, 23]


def core_times():
    out = {}
    for line in open('/proc/stat'):
        name = line.split()[0]
        if name.startswith('cpu') and name[3:].isdigit() and int(name[3:]) in CORES:
            v = [int(x) for x in line.split()[1:]]
            out[int(name[3:])] = (sum(v) - v[3] - v[4], sum(v))
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--log', required=True)
    args = p.parse_args()
    gpu = subprocess.Popen(
        [
            'nvidia-smi',
            '--query-gpu=utilization.gpu,utilization.encoder,utilization.decoder',
            '--format=csv,noheader,nounits',
            '-lms',
            '1000',
        ],
        stdout=subprocess.PIPE,
        text=True,
    )
    log = open(args.log, 'w', buffering=1)
    prev = core_times()
    for line in gpu.stdout:
        now = core_times()
        busy = {
            c: round(100 * (now[c][0] - prev[c][0]) / max(1, now[c][1] - prev[c][1]), 1)
            for c in CORES
        }
        prev = now
        g, enc, dec = (int(x) for x in line.split(','))
        log.write(
            json.dumps(
                {
                    't': time.time(),
                    'load1': float(open('/proc/loadavg').read().split()[0]),
                    'core_busy': busy,
                    'gpu': g,
                    'enc': enc,
                    'dec': dec,
                }
            )
            + '\n'
        )


if __name__ == '__main__':
    main()
