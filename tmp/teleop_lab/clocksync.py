#!/usr/bin/env python3
"""Offset between this host's monotonic clock and a peer's, over a quiet LAN.
serve: echoes each probe with the local monotonic time.
probe: prints offset_ns = peer clock - local clock, from the probe with the shortest round trip."""

import argparse
import json
import socket
import struct
import time

PROBE = struct.Struct('<Q')
REPLY = struct.Struct('<QQ')


def serve(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('0.0.0.0', port))
    while True:
        data, addr = sock.recvfrom(64)
        sock.sendto(REPLY.pack(PROBE.unpack(data)[0], time.monotonic_ns()), addr)


def probe(host, port, count):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.2)
    best = None
    for _ in range(count):
        t0 = time.monotonic_ns()
        sock.sendto(PROBE.pack(t0), (host, port))
        try:
            data = sock.recv(64)
        except socket.timeout:
            continue
        t1 = time.monotonic_ns()
        sent, remote = REPLY.unpack(data)
        if sent != t0:
            continue
        if best is None or t1 - t0 < best[0]:
            best = (t1 - t0, remote - (t0 + t1) // 2, (t0 + t1) // 2)
        time.sleep(0.005)
    print(json.dumps({'rtt_ns': best[0], 'offset_ns': best[1], 't': best[2]}))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('mode', choices=['serve', 'probe'])
    p.add_argument('--host', default='<server>')
    p.add_argument('--port', type=int, default=13499)
    p.add_argument('--count', type=int, default=200)
    args = p.parse_args()
    if args.mode == 'serve':
        serve(args.port)
    else:
        probe(args.host, args.port, args.count)


if __name__ == '__main__':
    main()
