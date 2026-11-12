#!/usr/bin/env python3
"""Operator side: receives, decodes and reads each frame's stamp; logs arrival and decode times."""

import argparse
import json
import os
import socket
import struct
import threading
import time

import gi

gi.require_version('Gst', '1.0')
gi.require_version('GstNet', '1.0')
gi.require_version('GstVideo', '1.0')
import barcode  # noqa: E402
from codecs_table import CODECS  # noqa: E402
from gi.repository import Gio, Gst, GstNet, GstVideo  # noqa: E402

TCP_HEADER = struct.Struct('<IIQ')


# Elements handed to rtpbin from Python handlers; see fec_decoder.
KEEP = []


def share_socket(pipe, port):
    """RTCP leaves from the port it arrives on, so a NAT in between passes the replies."""
    sock = Gio.Socket.new(Gio.SocketFamily.IPV4, Gio.SocketType.DATAGRAM, Gio.SocketProtocol.UDP)
    sock.bind(Gio.InetSocketAddress.new_from_string('0.0.0.0', port), True)
    for name in ('rtcp_in', 'rtcp_out'):
        element = pipe.get_by_name(name)
        element.set_property('socket', sock)
        element.set_property('close-socket', False)
    KEEP.append(sock)


def follow_peer(pipe):
    """Sends RTCP to the address the sender's RTCP comes from, which a NAT may rewrite."""
    out = pipe.get_by_name('rtcp_out')

    def on_rtcp(_pad, info):
        meta = GstNet.buffer_get_net_address_meta(info.get_buffer())
        if meta:
            addr = meta.addr
            host, port = addr.get_address().to_string(), addr.get_port()
            if (out.get_property('host'), out.get_property('port')) != (host, port):
                out.set_property('host', host)
                out.set_property('port', port)
        return Gst.PadProbeReturn.OK

    pipe.get_by_name('rtcp_in').get_static_pad('src').add_probe(Gst.PadProbeType.BUFFER, on_rtcp)


def build(args):
    c = CODECS[args.codec]
    rtp_caps = (
        f'application/x-rtp,media=video,clock-rate=90000,encoding-name={c["rtp"]},payload=96'
    )
    tail = (
        f'{c["parse"]} ! {args.decoder or c["dec"]} ! video/x-raw,format=NV12 ! '
        'appsink name=sink sync=false max-buffers=0 emit-signals=true'
    )
    if args.transport == 'udp':
        head = (
            f'udpsrc port={args.port} buffer-size=4194304 caps={rtp_caps} ! '
            f'rtpjitterbuffer latency={args.jitter_ms} drop-on-latency=true ! {c["depay"]} ! '
        )
        return Gst.parse_launch(head + tail)
    if args.transport == 'tcp':
        head = (
            f'appsrc name=src is-live=true format=time do-timestamp=true '
            f'caps={c["caps"]},stream-format=byte-stream,alignment=au ! '
        )
        return Gst.parse_launch(head + tail)
    # The session sends a PLI for a keyframe request only when the caps allow it (RFC 4585 SDP).
    # transport-cc and the TWCC extension make the session report arrival times for GCC.
    feedback = (
        ',rtcp-fb-nack=(boolean)true,rtcp-fb-nack-pli=(boolean)true,'
        'rtcp-fb-transport-cc=(boolean)true,extmap-1=(string)'
        'http://www.ietf.org/id/draft-holmer-rmcat-transport-wide-cc-extensions-01'
    )
    rtp_caps += feedback
    # With FEC, media and FEC packets both travel inside RED (pt 101), as WebRTC sends them: the
    # jitter buffer accepts one payload type per stream.
    red_caps = (
        'application/x-rtp,media=video,clock-rate=90000,encoding-name=RED,payload=101' + feedback
    )
    wire_pt = 101 if args.fec else 96
    # RED is unwrapped before the jitter buffer, so with FEC the wire caps name no payload type and
    # the jitter buffer takes each packet's caps from request-pt-map.
    wire_caps = (
        'application/x-rtp,media=video,clock-rate=90000' + feedback if args.fec else rtp_caps
    )
    peer = '127.0.0.1' if args.peer == 'auto' else args.peer
    pipe = Gst.parse_launch(
        f'udpsrc name=rtp_in port={args.port} buffer-size=4194304 '
        f'caps="{wire_caps}" '
        f'udpsrc name=rtcp_in port={args.port + 1} '
        f'udpsink name=rtcp_out host={peer} port={args.port + 5} sync=false async=false'
    )
    share_socket(pipe, args.port + 1)
    # The handlers must be connected before the pads are requested, so rtpbin is linked by hand.
    rtpbin = Gst.ElementFactory.make('rtpbin', 'rtpbin')
    rtpbin.set_property('latency', args.jitter_ms)
    # A stall releases its packets in one burst; dropping the oldest of them when the buffer
    # overflows breaks the reference chain, so --keep-late passes them on late instead.
    rtpbin.set_property('drop-on-latency', not args.keep_late)
    rtpbin.set_property('do-retransmission', True)
    # Lost-packet events are what make the depayloader ask for a keyframe (PLI).
    rtpbin.set_property('do-lost', True)
    rtpbin.set_property('rtp-profile', 3)
    # request-keyframe turns a decode gap into a PLI instead of waiting for the next GOP.
    video = Gst.parse_bin_from_description(
        f'{c["depay"]} name=depay request-keyframe=true wait-for-keyframe=true ! ' + tail, True
    )
    pipe.add(video)

    def on_pad(_rtpbin, pad):
        if not pad.get_name().startswith('recv_rtp_src_0_'):
            return
        if pad.get_name().endswith('_96'):
            pad.link(video.get_static_pad('sink'))
            video.sync_state_with_parent()
            return
        # FEC packets also leave rtpbin; an unlinked pad would stop the whole stream.
        sink = Gst.ElementFactory.make('fakesink')
        sink.set_property('async', False)
        pipe.add(sink)
        pad.link(sink.get_static_pad('sink'))
        sink.sync_state_with_parent()

    def pt_map(_rtpbin, _session, pt):
        if pt == 100:
            return Gst.Caps.from_string(
                'application/x-rtp,media=video,clock-rate=90000,encoding-name=ULPFEC,payload=100'
            )
        if pt == 101:
            return Gst.Caps.from_string(red_caps)
        if pt == 97:
            return Gst.Caps.from_string(
                f'application/x-rtp,media=video,clock-rate=90000,encoding-name=RTX,apt={wire_pt}'
            )
        return Gst.Caps.from_string(rtp_caps)

    def rtx_receiver(_rtpbin, _session):
        rtx = Gst.ElementFactory.make('rtprtxreceive', 'rtx')
        rtx.set_property(
            'payload-type-map',
            Gst.Structure.new_from_string(f'application/x-rtp-pt-map,{wire_pt}=(uint)97'),
        )
        aux = Gst.Bin.new()
        aux.add(rtx)
        last = rtx
        if args.fec:
            red = Gst.ElementFactory.make('rtpreddec')
            red.set_property('pt', 101)
            aux.add(red)
            rtx.link(red)
            last = red
        aux.add_pad(Gst.GhostPad.new('sink_0', rtx.get_static_pad('sink')))
        aux.add_pad(Gst.GhostPad.new('src_0', last.get_static_pad('src')))
        return aux

    rtpbin.connect('pad-added', on_pad)
    rtpbin.connect('request-pt-map', pt_map)
    rtpbin.connect('request-aux-receiver', rtx_receiver)
    if args.fec:
        storages = {}

        def on_storage(_rtpbin, storage, session):
            # FEC repairs from the packets kept here, so it covers the jitter buffer's window.
            storage.set_property('size-time', (args.jitter_ms + 100) * Gst.MSECOND)
            storages[session] = storage

        def fec_decoder(_rtpbin, session):
            fec = Gst.ElementFactory.make('rtpulpfecdec', 'fec')
            fec.set_property('pt', 100)
            fec.set_property('storage', storages[session])
            # rtpbin keeps the returned reference, which PyGObject also drops with its wrapper.
            KEEP.append(fec)
            return fec

        rtpbin.connect('new-storage', on_storage)
        rtpbin.connect('request-fec-decoder', fec_decoder)
    pipe.add(rtpbin)
    pipe.get_by_name('rtp_in').get_static_pad('src').link(
        rtpbin.request_pad_simple('recv_rtp_sink_0')
    )
    pipe.get_by_name('rtcp_in').get_static_pad('src').link(
        rtpbin.request_pad_simple('recv_rtcp_sink_0')
    )
    rtpbin.request_pad_simple('send_rtcp_src_0').link(
        pipe.get_by_name('rtcp_out').get_static_pad('sink')
    )
    if args.peer == 'auto':
        follow_peer(pipe)
    # Reports every 100 ms or so instead of every few seconds, so the sender's rate control can act.
    session = pipe.get_by_name('rtpsession0').get_property('internal-session')
    session.set_property('rtcp-min-interval', 100 * Gst.MSECOND)
    # Two members: immediate feedback mode sends each NACK and PLI at once (RFC 4585 3.4).
    session.set_property('rtcp-immediate-feedback-threshold', 2)
    return pipe


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--log', required=True)
    p.add_argument('--transport', choices=['udp', 'rtp', 'tcp'], default='udp')
    p.add_argument('--codec', choices=list(CODECS), default='h264')
    p.add_argument('--port', type=int, default=5000)
    p.add_argument(
        '--peer',
        default='10.77.0.1',
        help="RTCP destination; 'auto' answers whoever sends RTCP (sender behind NAT)",
    )
    p.add_argument('--decoder', help="decoder elements in place of the codec's default")
    p.add_argument('--fec', action='store_true', help='expect RED-wrapped ULPFEC (rtp only)')
    p.add_argument('--repeat-pli', action='store_true', help='repeat PLI while frozen (rtp only)')
    p.add_argument('--keep-late', action='store_true', help='never drop late packets (rtp only)')
    p.add_argument('--jitter-ms', type=int, default=50)
    p.add_argument('--width', type=int, default=896)
    p.add_argument('--seconds', type=float, default=70)
    p.add_argument('--idle-s', type=float, default=15)
    p.add_argument('--http-port', type=int, help='serve the decoded video as MJPEG on this port')
    args = p.parse_args()
    Gst.init(None)
    pipe = build(args)
    view = None
    if args.http_port:
        from viewer import Viewer

        view = Viewer(args.http_port)
    log = open(args.log, 'w')
    lock = threading.Lock()

    def write(entry):
        with lock:
            log.write(json.dumps(entry) + '\n')

    last = [None]

    def on_frame(sink):
        sample = sink.emit('pull-sample')
        now = time.monotonic_ns()
        last[0] = now
        buf = sample.get_buffer()
        ok, info = buf.map(Gst.MapFlags.READ)
        # The sender may change the picture size, so the row stride comes from the caps.
        vinfo = GstVideo.VideoInfo.new_from_caps(sample.get_caps())
        stride = vinfo.stride[0]
        index = barcode.read(info.data, stride) if ok else None
        if view and ok:
            view.offer(info.data, vinfo.width, vinfo.height, stride)
        buf.unmap(info)
        write({'ev': 'dec', 'i': index, 't': now})
        return Gst.FlowReturn.OK

    pipe.get_by_name('sink').connect('new-sample', on_frame)
    depay = pipe.get_by_name('depay')
    if depay:

        def on_upstream(_pad, info):
            event = info.get_event()
            if GstVideo.video_event_is_force_key_unit(event):
                write({'ev': 'key_request', 't': time.monotonic_ns()})
            return Gst.PadProbeReturn.OK

        depay.get_static_pad('sink').add_probe(Gst.PadProbeType.EVENT_UPSTREAM, on_upstream)

    if args.transport == 'tcp':
        src = pipe.get_by_name('src')
        server = socket.create_server(('0.0.0.0', args.port))

        def read_exact(conn, n):
            data = bytearray()
            while len(data) < n:
                chunk = conn.recv(n - len(data))
                if not chunk:
                    return None
                data += chunk
            return bytes(data)

        def recv_loop():
            conn, _ = server.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            while True:
                head = read_exact(conn, TCP_HEADER.size)
                if head is None:
                    return
                size, index, _ = TCP_HEADER.unpack(head)
                data = read_exact(conn, size)
                if data is None:
                    return
                write({'ev': 'recv', 'i': index, 't': time.monotonic_ns()})
                src.emit('push-buffer', Gst.Buffer.new_wrapped(data))

        threading.Thread(target=recv_loop, daemon=True).start()

    pipe.set_state(Gst.State.PLAYING)
    # Ends when the stream has been quiet for idle_s after its first frame, or at the time limit.
    deadline = time.monotonic() + args.seconds
    started = time.monotonic_ns()
    asked = 0
    while time.monotonic() < deadline:
        time.sleep(0.05)
        now = time.monotonic_ns()
        if last[0] is not None and now - last[0] > args.idle_s * 1e9:
            break
        # The depayloader asks for a keyframe once per gap; if that keyframe is lost too, ask
        # again every 250 ms while no frame decodes instead of waiting for the next GOP.
        # Before the first frame the start time stands in, so a lost first keyframe is asked for too.
        if (
            depay
            and args.repeat_pli
            and now - (last[0] or started) > 300e6
            and now - asked > 250e6
        ):
            depay.send_event(
                GstVideo.video_event_new_upstream_force_key_unit(Gst.CLOCK_TIME_NONE, True, 0)
            )
            asked = now
            write({'ev': 'pli_repeat', 't': now})
    pipe.set_state(Gst.State.NULL)
    log.close()
    # Interpreter teardown frees the elements in KEEP a second time and crashes; the log is closed.
    os._exit(0)


main()
