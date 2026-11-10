"""Serves the receiver's latest decoded frame over HTTP for watching from a browser on the LAN.
The page polls /frame.jpg, so it survives receiver restarts and shows how old the picture is.
Frames are converted only while a browser has asked recently, and only the newest one."""
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

PAGE = b"""<!doctype html><meta name=viewport content="width=device-width">
<title>teleop view</title>
<body style="margin:0;background:#000;color:#fff;font:16px sans-serif">
<img id=v style="width:100vw;height:calc(100vh - 28px);object-fit:contain;display:block">
<div id=s style="height:28px;line-height:28px;padding:0 8px"></div>
<script>
const v = document.getElementById('v'), s = document.getElementById('s');
let seq = -1, last = Date.now();
async function loop() {
  for (;;) {
    try {
      const r = await fetch('/frame.jpg?after=' + seq, {cache: 'no-store'});
      if (r.status === 200) {
        seq = +r.headers.get('X-Seq');
        const url = URL.createObjectURL(await r.blob());
        v.onload = () => URL.revokeObjectURL(url);
        v.src = url;
        last = Date.now();
      }
    } catch (e) {
      await new Promise(f => setTimeout(f, 500));
    }
  }
}
setInterval(() => {
  const age = (Date.now() - last) / 1000;
  s.textContent = age < 0.5 ? 'live' : 'no new frame for ' + age.toFixed(1) + ' s';
  s.style.background = age < 0.5 ? '#063' : '#a00';
}, 100);
loop();
</script>"""


class Viewer:
    def __init__(self, port):
        self.cond = threading.Condition()
        self.frame = None
        self.seq = 0
        self.asked = 0.0
        viewer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_args):
                pass

            def do_GET(self):
                if not self.path.startswith("/frame.jpg"):
                    self.reply(200, "text/html", PAGE)
                    return
                after = int(self.path.partition("after=")[2] or -1)
                jpg, seq = viewer.next_jpeg(after)
                if jpg is None:
                    self.reply(204, "image/jpeg", b"")
                    return
                self.reply(200, "image/jpeg", jpg, {"X-Seq": str(seq)})

            def reply(self, code, kind, body, headers=None):
                self.send_response(code)
                self.send_header("Content-Type", kind)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                for k, v in (headers or {}).items():
                    self.send_header(k, v)
                self.end_headers()
                self.wfile.write(body)

        server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()

    def offer(self, data, width, height, stride):
        """Called per decoded NV12 frame; copies it only while a browser is polling."""
        if time.monotonic() - self.asked > 2:
            return
        with self.cond:
            self.frame = (bytes(data[:stride * height * 3 // 2]), width, height, stride)
            self.seq += 1
            self.cond.notify_all()

    def next_jpeg(self, after):
        """Waits up to 1 s for a frame newer than `after`."""
        self.asked = time.monotonic()
        with self.cond:
            if not self.cond.wait_for(lambda: self.seq != after and self.frame, timeout=1):
                return None, None
            data, width, height, stride = self.frame
            seq = self.seq
        nv12 = np.frombuffer(data, np.uint8).reshape(height * 3 // 2, stride)[:, :width]
        ok, jpg = cv2.imencode(".jpg", cv2.cvtColor(nv12, cv2.COLOR_YUV2BGR_NV12),
                               [cv2.IMWRITE_JPEG_QUALITY, 80])
        return jpg.tobytes(), seq
