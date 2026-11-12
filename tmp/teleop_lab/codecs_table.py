"""Encoder, parser and RTP element names per codec; settings mirror the rover's fixed-bitrate pipeline."""

NVENC = (
    'preset=p1 tune=ultra-low-latency rate-control=cbr bitrate={kbps} '
    'vbv-buffer-size={vbv} gop-size={gop} b-frames=0 rc-lookahead=0 zero-reorder-delay=true'
)

CODECS = {
    'h264': {
        'enc': 'nvcudah264enc ' + NVENC,
        'parse': 'h264parse',
        'pay': 'rtph264pay',
        'depay': 'rtph264depay',
        'dec': 'nvh264dec',
        'caps': 'video/x-h264',
        'rtp': 'H264',
    },
    'h265': {
        'enc': 'nvcudah265enc ' + NVENC,
        'parse': 'h265parse',
        'pay': 'rtph265pay',
        'depay': 'rtph265depay',
        'dec': 'nvh265dec',
        'caps': 'video/x-h265',
        'rtp': 'H265',
    },
}


def encoder(codec, kbps, gop, buffer_ms):
    return CODECS[codec]['enc'].format(kbps=kbps, vbv=max(kbps * buffer_ms // 1000, 1), gop=gop)
