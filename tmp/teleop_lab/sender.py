#!/usr/bin/env python3
"""Vehicle side: plays a clip at live pace, stamps each frame, encodes and sends over UDP/RTP or TCP."""

import argparse
import collections
import json
import os
import select
import socket
import struct
import threading
import time

import cv2
import gi
import numpy as np

gi.require_version('Gst', '1.0')
gi.require_version('GstRtp', '1.0')
gi.require_version('GstVideo', '1.0')
import barcode  # noqa: E402
from codecs_table import CODECS, encoder  # noqa: E402
from gi.repository import Gio, Gst, GstRtp, GstVideo  # noqa: E402
from ratectl import Aimd  # noqa: E402

TWCC_URI = 'http://www.ietf.org/id/draft-holmer-rmcat-transport-wide-cc-extensions-01'
# rtpgccbwe comes from gst-plugins-rs, built in this tree.
GST_RS = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '../thirdparty/gst-plugins-rs/target/release'
)
TCP_HEADER = struct.Struct('<IIQ')  # size, frame index, encoder output time in ns
# Objects that GStreamer elements hold without a reference of their own.
KEEP = []
TCP_NOTSENT_LOWAT = 25  # linux/tcp.h; not exported by the socket module


def to_nv12(frames, width, height):
    # NVENC takes NV12, not I420: same luma, interleaved chroma.
    luma = width * height
    quarter = luma // 4
    out = frames.copy()
    out[:, luma::2] = frames[:, luma : luma + quarter]
    out[:, luma + 1 :: 2] = frames[:, luma + quarter :]
    return out


def resize_nv12(frame, width, height, to_width, to_height):
    y = frame[: width * height].reshape(height, width)
    uv = frame[width * height :].reshape(height // 2, width // 2, 2)
    small_y = cv2.resize(y, (to_width, to_height), interpolation=cv2.INTER_AREA)
    small_uv = cv2.resize(uv, (to_width // 2, to_height // 2), interpolation=cv2.INTER_AREA)
    return np.concatenate([small_y.ravel(), small_uv.ravel()])


def raw_caps(width, height, fps):
    return Gst.Caps.from_string(
        f'video/x-raw,format=NV12,width={width},height={height},framerate={fps}/1'
    )


def build(args):
    c = CODECS[args.codec]
    src = (
        f'appsrc name=src is-live=true format=time block=false do-timestamp=false '
        f'caps=video/x-raw,format=NV12,width={args.width},height={args.height},'
        f'framerate={args.fps}/1 ! {encoder(args.codec, args.kbps, args.gop, args.buffer_ms)} '
        f'name=enc ! {c["parse"]} config-interval=-1 ! '
    )
    if args.transport == 'udp':
        tail = (
            f'{c["caps"]},stream-format=byte-stream,alignment=au ! {c["pay"]} mtu=1200 pt=96 '
            f'config-interval=-1 ! udpsink host={args.host} port={args.port} sync=false'
        )
    elif args.transport == 'rtp':
        # FEC goes before rtpbin: multipacket ULPFEC spans several frames so a burst inside one
        # frame is repairable, and RED carries media and FEC under one payload type.
        fec = (
            f'! rtpulpfecenc pt=100 percentage={args.fec} multipacket=true ! '
            'rtpredenc pt=101 allow-no-red-blocks=true name=red '
            if args.fec
            else ''
        )
        tail = (
            f'{c["caps"]},stream-format=byte-stream,alignment=au ! {c["pay"]} mtu=1200 pt=96 '
            f'config-interval=-1 name=payloader {fec}'
            f'udpsink name=rtp_out host={args.host} port={args.port} sync=false '
            f'udpsink name=rtcp_out host={args.host} port={args.port + 1} sync=false async=false '
            f'udpsrc name=rtcp_in port={args.port + 5}'
        )
    else:
        tail = (
            f'{c["caps"]},stream-format=byte-stream,alignment=au ! '
            'appsink name=sink sync=false max-buffers=0 emit-signals=false'
        )
    pipe = Gst.parse_launch(src + tail)
    if args.transport == 'rtp':
        # RTCP leaves from the port it arrives on, so a NAT in between passes the receiver's
        # reports back.
        sock = Gio.Socket.new(
            Gio.SocketFamily.IPV4, Gio.SocketType.DATAGRAM, Gio.SocketProtocol.UDP
        )
        sock.bind(Gio.InetSocketAddress.new_from_string('0.0.0.0', args.port + 5), True)
        for name in ('rtcp_in', 'rtcp_out'):
            pipe.get_by_name(name).set_property('socket', sock)
            pipe.get_by_name(name).set_property('close-socket', False)
        KEEP.append(sock)
        # RTP with RTCP feedback (AVPF): NACK is answered from the RTX buffer, PLI forces a
        # keyframe. The aux-sender handler must be connected before the send pad is requested.
        rtpbin = Gst.ElementFactory.make('rtpbin', 'rtpbin')
        rtpbin.set_property('rtp-profile', 3)
        if args.gcc:
            # Transport-wide sequence numbers on every packet; the receiver reports their arrival
            # times (TWCC) and rtpgccbwe estimates the bandwidth from them.
            ext = GstRtp.RTPHeaderExtension.create_from_uri(TWCC_URI)
            ext.set_id(1)
            pipe.get_by_name('payloader').emit('add-extension', ext)
        rtpbin.connect(
            'request-aux-sender',
            lambda _b, _s: rtx_sender(101 if args.fec else 96, args if args.gcc else None),
        )
        pipe.add(rtpbin)
        pipe.get_by_name('red' if args.fec else 'payloader').get_static_pad('src').link(
            rtpbin.request_pad_simple('send_rtp_sink_0')
        )
        rtpbin.get_static_pad('send_rtp_src_0').link(
            pipe.get_by_name('rtp_out').get_static_pad('sink')
        )
        rtpbin.request_pad_simple('send_rtcp_src_0').link(
            pipe.get_by_name('rtcp_out').get_static_pad('sink')
        )
        pipe.get_by_name('rtcp_in').get_static_pad('src').link(
            rtpbin.request_pad_simple('recv_rtcp_sink_0')
        )
    return pipe


def rtx_sender(wire_pt, gcc):
    rtx = Gst.ElementFactory.make('rtprtxsend', 'rtx')
    rtx.set_property(
        'payload-type-map',
        Gst.Structure.new_from_string(f'application/x-rtp-pt-map,{wire_pt}=(uint)97'),
    )
    rtx.set_property('max-size-time', 1000)
    aux = Gst.Bin.new()
    aux.add(rtx)
    first = rtx
    if gcc:
        # rtpgccbwe must sit in the aux sender, where it sees the packets and the TWCC feedback.
        bwe = Gst.ElementFactory.make('rtpgccbwe', 'bwe')
        bwe.set_property('min-bitrate', gcc.min_kbps * 1000)
        bwe.set_property('max-bitrate', gcc.kbps * 1000)
        bwe.set_property('estimated-bitrate', gcc.kbps * 1000)
        aux.add(bwe)
        bwe.link(rtx)
        first = bwe
    aux.add_pad(Gst.GhostPad.new('sink_0', first.get_static_pad('sink')))
    aux.add_pad(Gst.GhostPad.new('src_0', rtx.get_static_pad('src')))
    return aux


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--clip', required=True)
    p.add_argument('--log', required=True)
    p.add_argument('--transport', choices=['udp', 'rtp', 'tcp'], default='udp')
    p.add_argument('--codec', choices=list(CODECS), default='h264')
    p.add_argument('--host', default='10.77.0.2')
    p.add_argument('--port', type=int, default=5000)
    p.add_argument('--kbps', type=int, default=2000)
    p.add_argument('--gop', type=int, default=60)
    p.add_argument('--buffer-ms', type=int, default=100)
    p.add_argument('--tcp-queue-ms', type=int, default=0)
    p.add_argument(
        '--tcp-lowat-kb',
        type=int,
        default=0,
        help='keep at most this much unsent data in the kernel; a frame that does not '
        'fit is dropped like a full queue',
    )
    p.add_argument('--tcp-cc', help='TCP congestion control, e.g. bbr')
    p.add_argument('--adapt', action='store_true', help='AIMD encoder bitrate')
    p.add_argument('--min-kbps', type=int, default=300)
    p.add_argument('--fec', type=int, default=0, help='ULPFEC overhead in percent (rtp only)')
    p.add_argument('--gcc', action='store_true', help='GCC bitrate from TWCC (rtp only)')
    p.add_argument(
        '--scale-kbps',
        type=int,
        default=0,
        help='below this target rate send 640x360, above 1.4 times it full size',
    )
    p.add_argument('--width', type=int, default=896)
    p.add_argument('--height', type=int, default=504)
    p.add_argument('--fps', type=int, default=30)
    p.add_argument('--seconds', type=float, default=60)
    args = p.parse_args()
    if args.gcc:
        os.environ['GST_PLUGIN_PATH'] = GST_RS
    Gst.init(None)

    size = args.width * args.height * 3 // 2
    clip = np.fromfile(args.clip, np.uint8)
    clip = to_nv12(clip[: len(clip) // size * size].reshape(-1, size), args.width, args.height)
    pipe = build(args)
    src = pipe.get_by_name('src')
    log = open(args.log, 'w')
    lock = threading.Lock()
    encoded = []

    def write(entry):
        with lock:
            log.write(json.dumps(entry) + '\n')

    def on_encoded(_pad, info):
        # Frames leave the encoder in order and none are dropped, so the n-th output is frame n.
        n = len(encoded)
        encoded.append(time.monotonic_ns())
        write({'ev': 'enc', 'i': n, 't': encoded[-1], 'size': info.get_buffer().get_size()})
        return Gst.PadProbeReturn.OK

    pipe.get_by_name('enc').get_static_pad('src').add_probe(Gst.PadProbeType.BUFFER, on_encoded)
    key_requests = [0]

    def on_upstream(_pad, info):
        if GstVideo.video_event_is_force_key_unit(info.get_event()):
            key_requests[0] += 1
        return Gst.PadProbeReturn.OK

    pipe.get_by_name('enc').get_static_pad('src').add_probe(
        Gst.PadProbeType.EVENT_UPSTREAM, on_upstream
    )

    enc = pipe.get_by_name('enc')
    rate = Aimd(args.kbps, args.min_kbps) if args.adapt else None

    # The capture loop applies the size that set_rate asks for; at low rates a smaller picture
    # looks better and its keyframes are a quarter the size, so it recovers faster.
    size_state = {'small': False, 'want_small': False, 'changed': 0.0}

    def set_rate(kbps):
        if kbps is None:
            return
        enc.set_property('bitrate', kbps)
        write({'ev': 'rate', 'kbps': kbps, 't': time.monotonic_ns()})
        if not args.scale_kbps or time.monotonic() - size_state['changed'] < 2.0:
            return
        if kbps < args.scale_kbps:
            size_state['want_small'] = True
        elif kbps > args.scale_kbps * 1.4:
            size_state['want_small'] = False

    bwe = pipe.get_by_name('bwe')
    if bwe:
        bwe.connect(
            'notify::estimated-bitrate',
            lambda e, _p: set_rate(e.get_property('estimated-bitrate') // 1000),
        )

    sender = None
    if args.transport == 'tcp':
        sock = socket.create_connection((args.host, args.port))
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        if args.tcp_lowat_kb:
            sock.setsockopt(socket.IPPROTO_TCP, TCP_NOTSENT_LOWAT, args.tcp_lowat_kb * 1024)
        if args.tcp_cc:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_CONGESTION, args.tcp_cc.encode())
        sink = pipe.get_by_name('sink')

        # (stream offset after the frame, send time) for frames not yet acknowledged.
        unacked = collections.deque()
        state = {'min_rtt_ms': float('inf')}

        def queue_ms():
            # How long the oldest unacknowledged frame has waited beyond one round trip. Byte
            # counts mislead: a keyframe above the limit is still in flight one RTT later.
            info = sock.getsockopt(socket.IPPROTO_TCP, socket.TCP_INFO, 136)
            (rtt_us,) = struct.unpack_from('<I', info, 68)
            (acked,) = struct.unpack_from('<Q', info, 120)
            state['min_rtt_ms'] = min(state['min_rtt_ms'], rtt_us / 1000)
            while unacked and unacked[0][0] <= acked:
                unacked.popleft()
            if not unacked:
                return 0.0
            return (time.monotonic_ns() - unacked[0][1]) / 1e6 - state['min_rtt_ms']

        def send_loop():
            n = sent_bytes = 0
            dropping = asked = False
            while True:
                # None comes back both before PLAYING and at EOS; only EOS ends the loop.
                sample = sink.emit('try-pull-sample', Gst.SECOND // 10)
                if sample is None:
                    if sink.get_property('eos'):
                        return
                    continue
                buf = sample.get_buffer()
                key = not buf.has_flags(Gst.BufferFlags.DELTA_UNIT)
                queued = queue_ms()
                if rate:
                    set_rate(rate.update(queued > 100, queued < 25))
                if args.tcp_queue_ms:
                    full = queued > args.tcp_queue_ms
                    if args.tcp_lowat_kb:
                        # Writable only while the unsent bytes are under the low-water mark.
                        full = full or not select.select([], [sock], [], 0)[1]
                    if full:
                        # A dropped frame breaks the reference chain, so drop until a keyframe.
                        dropping, asked = True, False
                    elif dropping and key:
                        dropping = False
                    elif dropping and not asked:
                        # Ask once the queue has drained, so the keyframe is not dropped as well.
                        sink.send_event(
                            GstVideo.video_event_new_upstream_force_key_unit(
                                Gst.CLOCK_TIME_NONE, True, 0
                            )
                        )
                        asked = True
                    if dropping:
                        write({'ev': 'drop', 'i': n, 't': time.monotonic_ns()})
                        n += 1
                        continue
                data = buf.extract_dup(0, buf.get_size())
                msg = TCP_HEADER.pack(len(data), n, encoded[n]) + data
                sock.sendall(msg)
                sent_bytes += len(msg)
                unacked.append((sent_bytes, time.monotonic_ns()))
                write({'ev': 'sent', 'i': n, 't': time.monotonic_ns()})
                n += 1

        sender = threading.Thread(target=send_loop)
    elif args.transport == 'rtp' and rate:
        # Loss-based control from RTCP receiver reports, the loss half of GCC. The reports are
        # read off the incoming RTCP: polling the session stats from Python deadlocks.
        state = {'min_rtt': None}

        def on_rtcp(_pad, info):
            buf = info.get_buffer()
            rtcp = GstRtp.RTCPBuffer()
            if not GstRtp.RTCPBuffer.map(buf, Gst.MapFlags.READ, rtcp):
                return Gst.PadProbeReturn.OK
            packet = GstRtp.RTCPPacket()
            more = rtcp.get_first_packet(packet)
            while more:
                if packet.get_type() == GstRtp.RTCPType.PSFB:
                    write({'ev': 'psfb', 'fmt': packet.fb_get_type(), 't': time.monotonic_ns()})
                if packet.get_type() in (GstRtp.RTCPType.RR, GstRtp.RTCPType.SR):
                    for n in range(packet.get_rb_count()):
                        on_report(*packet.get_rb(n))
                more = packet.move_to_next()
            rtcp.unmap()
            return Gst.PadProbeReturn.OK

        def on_report(_ssrc, fractionlost, _lost, _seq, _jitter, lsr, dlsr):
            if lsr == 0:
                return
            # RTT from the middle 32 bits of NTP time, as RFC 3550 6.4.1 defines it.
            now = int((time.time() + 2208988800) * 65536) & 0xFFFFFFFF
            rtt = ((now - lsr - dlsr) & 0xFFFFFFFF) / 65536
            lost = fractionlost / 256
            state['min_rtt'] = rtt if state['min_rtt'] is None else min(state['min_rtt'], rtt)
            base = state['min_rtt']
            write({'ev': 'rr', 'lost': lost, 'rtt': rtt, 't': time.monotonic_ns()})
            set_rate(
                rate.update(
                    lost > 0.1 or rtt > 2 * base + 0.05, lost < 0.02 and rtt < 1.5 * base + 0.02
                )
            )

        pipe.get_by_name('rtcp_in').get_static_pad('src').add_probe(
            Gst.PadProbeType.BUFFER, on_rtcp
        )

    pipe.set_state(Gst.State.PLAYING)
    if sender:
        sender.start()
    period = 1 / args.fps
    start = time.monotonic()
    total = int(args.seconds * args.fps)
    for i in range(total):
        delay = start + i * period - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        if size_state['want_small'] != size_state['small']:
            size_state['small'] = size_state['want_small']
            size_state['changed'] = time.monotonic()
            w, h = (640, 360) if size_state['small'] else (args.width, args.height)
            src.set_property('caps', raw_caps(w, h, args.fps))
            write({'ev': 'size', 'w': w, 't': time.monotonic_ns()})
        frame = clip[i % len(clip)]
        if size_state['small']:
            frame = resize_nv12(frame, args.width, args.height, 640, 360)
            barcode.stamp(frame, 640, i)
        else:
            frame = frame.copy()
            barcode.stamp(frame, args.width, i)
        buf = Gst.Buffer.new_wrapped(frame.tobytes())
        buf.pts = i * Gst.SECOND // args.fps
        buf.duration = Gst.SECOND // args.fps
        write({'ev': 'cap', 'i': i, 't': time.monotonic_ns()})
        src.emit('push-buffer', buf)
    src.emit('end-of-stream')
    pipe.get_bus().timed_pop_filtered(5 * Gst.SECOND, Gst.MessageType.EOS)
    if sender:
        sender.join()
    rtx = pipe.get_by_name('rtx')
    write(
        {
            'ev': 'stats',
            'key_requests': key_requests[0],
            'rtx_requests': rtx.get_property('num-rtx-requests') if rtx else None,
            'rtx_packets': rtx.get_property('num-rtx-packets') if rtx else None,
        }
    )
    pipe.set_state(Gst.State.NULL)
    log.close()


main()
