#!/usr/bin/env python3
"""Joins sender and receiver logs by frame index into latency, per-segment latency, loss and freeze."""

import argparse
import json

FREEZE_MS = 100
WARMUP_S = 1.0


def load(path):
    events = {}
    corrupted = 0
    decoded = []
    for line in open(path):
        e = json.loads(line)
        if e['ev'] == 'stats':
            events['stats'] = e
            continue
        if 'i' not in e:
            continue
        if e['ev'] == 'dec':
            if e['i'] is None:
                corrupted += 1
                continue
            decoded.append((e['t'], e['i']))
        events.setdefault(e['ev'], {}).setdefault(e['i'], e['t'])
    return events, corrupted, decoded


def pct(values, q):
    if not values:
        return None
    ordered = sorted(values)
    return round(ordered[min(len(ordered) - 1, int(q * len(ordered)))], 1)


def stats(values):
    return {
        'p50': pct(values, 0.5),
        'p95': pct(values, 0.95),
        'p99': pct(values, 0.99),
        'max': pct(values, 1.0),
    }


def summarize(sender_log, receiver_log, fps):
    tx, _, _ = load(sender_log)
    rx, corrupted, decoded = load(receiver_log)
    cap, enc, dec = tx['cap'], tx.get('enc', {}), rx.get('dec', {})
    t0 = min(cap.values())
    frames = [i for i, t in cap.items() if (t - t0) / 1e9 >= WARMUP_S]

    def seg(a, b):
        return [(b[i] - a[i]) / 1e6 for i in frames if i in a and i in b]

    shown = [i for i in frames if i in dec]
    segments = {'encode': stats(seg(cap, enc))}
    if 'sent' in tx:
        segments['send_queue'] = stats(seg(enc, tx['sent']))
        segments['network'] = stats(seg(tx['sent'], rx.get('recv', {})))
        segments['decode'] = stats(seg(rx.get('recv', {}), dec))
    else:
        segments['network_jitter_decode'] = stats(seg(enc, dec))

    # The run's first and last capture bound the gaps, so a stream that stops early counts as frozen.
    times = (
        [cap[frames[0]]] + sorted(t for t, i in decoded if i in set(frames)) + [max(cap.values())]
    )
    gaps = [(b - a) / 1e6 for a, b in zip(times, times[1:])]
    freezes = [g for g in gaps if g > FREEZE_MS]
    duration = (max(cap.values()) - t0) / 1e9 - WARMUP_S
    total = stats(seg(cap, dec))
    late = sum(1 for v in seg(cap, dec) if v > 200)
    return {
        'frames': len(frames),
        'shown_pct': round(100 * len(shown) / len(frames), 1),
        'corrupted': corrupted,
        'late_200ms_pct': round(100 * late / len(frames), 1),
        'latency_ms': total,
        'freeze_count': len(freezes),
        'freeze_pct': round(100 * sum(g - 1000 / fps for g in freezes) / 1000 / duration, 1),
        'longest_freeze_ms': round(max(freezes), 0) if freezes else 0,
        'segments_ms': segments,
        'sender_stats': tx.get('stats'),
    }


def main():
    p = argparse.ArgumentParser()
    p.add_argument('sender_log')
    p.add_argument('receiver_log')
    p.add_argument('--fps', type=int, default=30)
    args = p.parse_args()
    print(json.dumps(summarize(args.sender_log, args.receiver_log, args.fps), indent=1))


if __name__ == '__main__':
    main()
