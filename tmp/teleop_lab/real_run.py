#!/usr/bin/env python3
"""Real-network runs: the sender here goes out over the phone tether, the receiver runs on a LAN
host behind the home router's port forward. Both logs are put on this host's clock with
clocksync.py, measured over the LAN before and after each run. A ping over the tether runs
alongside so stalls can be matched to the radio link. Writes summaries in repeat.sh's format.
Usage: real_run.py OUT SECONDS REPS CASES_FILE"""

import argparse
import json
import os
import shlex
import subprocess
import time

import analyze

HERE = os.path.dirname(os.path.abspath(__file__))
SSH = ['sshpass', '-e', 'ssh', '-o', 'BatchMode=no']
DECODER = 'avdec_h264 max-threads=1 ! videoconvert'


def remote(args, cmd, **kw):
    return subprocess.run(SSH + [args.remote, cmd], check=True, **kw)


def offset(args):
    out = subprocess.run(
        ['python3', 'clocksync.py', 'probe', '--host', args.lan_host],
        check=True,
        capture_output=True,
        text=True,
        cwd=HERE,
    ).stdout
    return json.loads(out)


def to_local(path, before, after):
    """Rewrites the receiver log in place onto this host's clock, interpolating the offset."""
    span = after['t'] - before['t']
    entries = [json.loads(line) for line in open(path)]
    with open(path, 'w') as f:
        for e in entries:
            if 't' in e:
                frac = (e['t'] - before['offset_ns'] - before['t']) / span
                e['t'] -= round(
                    before['offset_ns'] + frac * (after['offset_ns'] - before['offset_ns'])
                )
            f.write(json.dumps(e) + '\n')


def check_route(args):
    """A tether reconnect drops the host route, and the stream would silently take the LAN."""
    route = subprocess.run(
        ['ip', 'route', 'get', args.public_host], capture_output=True, text=True, check=True
    ).stdout
    if f'dev {args.tether_dev} ' not in route:
        raise SystemExit(f'route to {args.public_host} does not use {args.tether_dev}: {route}')


def run_case(args, name, seconds, tx, rx):
    check_route(args)
    before = offset(args)
    rx_cmd = (
        f'cd teleop_lab && exec python3 -s receiver.py --log runs/{name}.rx.jsonl '
        f'--seconds {seconds + 30} --port {args.port} --peer auto --http-port 18080 '
        f'--decoder {shlex.quote(DECODER)} {rx} > runs/{name}.rx.out 2>&1'
    )
    receiver = subprocess.Popen(SSH + [args.remote, rx_cmd])
    for _ in range(50):
        listening = subprocess.run(
            SSH
            + [args.remote, f"ss -Hlnu 'sport = :{args.port}'; ss -Hlnt 'sport = :{args.port}'"],
            capture_output=True,
            text=True,
        ).stdout
        if listening.strip():
            break
        time.sleep(0.2)
    time.sleep(1)
    ping = subprocess.Popen(
        ['ping', '-D', '-O', '-i', '0.1', '-I', args.tether_dev, '1.1.1.1'],
        stdout=open(f'runs/{name}.ping.txt', 'w'),
        stderr=subprocess.STDOUT,
    )
    monitor = subprocess.Popen(['python3', 'monitor.py', '--log', f'runs/{name}.mon.jsonl'])
    subprocess.run(
        [
            'taskset',
            '-c',
            '20,21',
            'python3',
            '-s',
            'sender.py',
            '--clip',
            'clips/campus.i420',
            '--log',
            f'runs/{name}.tx.jsonl',
            '--seconds',
            str(seconds),
            '--host',
            args.public_host,
            '--port',
            str(args.port),
        ]
        + tx.split(),
        stdout=open(f'runs/{name}.tx.out', 'w'),
        stderr=subprocess.STDOUT,
    )
    receiver.wait()
    for proc in (ping, monitor):
        proc.terminate()
        proc.wait()
    after = offset(args)
    for ext in ('rx.jsonl', 'rx.out'):
        subprocess.run(
            ['sshpass', '-e', 'scp', '-q', f'{args.remote}:teleop_lab/runs/{name}.{ext}', 'runs/'],
            check=True,
        )
    to_local(f'runs/{name}.rx.jsonl', before, after)
    return before, after


def main():
    p = argparse.ArgumentParser()
    p.add_argument('tag')
    p.add_argument('seconds', type=int)
    p.add_argument('reps', type=int)
    p.add_argument('cases')
    p.add_argument('--remote', default='<user>@<server>')
    p.add_argument('--lan-host', default='<server>')
    p.add_argument('--public-host', default='<public-host>')
    p.add_argument('--port', type=int, default=13438)
    p.add_argument('--tether-dev', default='enx6aefdce43b83')
    args = p.parse_args()
    os.chdir(HERE)
    cases = [
        line.rstrip('\n').split('|')
        for line in open(args.cases)
        if line.strip() and not line.startswith('#')
    ]
    out = open(f'runs/{args.tag}.jsonl', 'a')
    for rep in range(1, args.reps + 1):
        for method, tx, rx in cases:
            name = f'{args.tag}_r{rep}_{method}'
            before, after = run_case(args, name, args.seconds, tx, rx)
            s = analyze.summarize(f'runs/{name}.tx.jsonl', f'runs/{name}.rx.jsonl', 30)
            mon = [json.loads(line) for line in open(f'runs/{name}.mon.jsonl')]
            s['interference'] = {'load1_max': max(m['load1'] for m in mon)}
            s['clock'] = {
                'offset_drift_ns': after['offset_ns'] - before['offset_ns'],
                'rtt_ns': max(before['rtt_ns'], after['rtt_ns']),
            }
            out.write(
                json.dumps({'case': name, 'method': method, 'profile': 'real', 'rep': rep, **s})
                + '\n'
            )
            out.flush()
            print(name, s['shown_pct'], s['latency_ms']['p99'], s['longest_freeze_ms'], flush=True)


if __name__ == '__main__':
    main()
