"""Encoder bitrate control: multiplicative decrease on congestion, additive increase when clear."""

import time


class Aimd:
    def __init__(self, max_kbps, min_kbps, step_kbps=100, factor=0.8, hold_s=0.3, probe_s=1.0):
        self.kbps = max_kbps
        self.max_kbps = max_kbps
        self.min_kbps = min_kbps
        self.step_kbps = step_kbps
        self.factor = factor
        self.hold_s = hold_s
        self.probe_s = probe_s
        self.last_cut = 0.0
        self.clear_since = None

    def update(self, congested, clear, now=None):
        """Returns the new rate when it changes, else None."""
        now = time.monotonic() if now is None else now
        if congested:
            self.clear_since = None
            # One cut per hold period: the encoder needs time before the queue reflects it.
            if now - self.last_cut < self.hold_s:
                return None
            self.last_cut = now
            return self._set(max(self.min_kbps, int(self.kbps * self.factor)))
        if not clear:
            self.clear_since = None
            return None
        if self.clear_since is None:
            self.clear_since = now
        if now - self.clear_since < self.probe_s:
            return None
        self.clear_since = now
        return self._set(min(self.max_kbps, self.kbps + self.step_kbps))

    def _set(self, kbps):
        if kbps == self.kbps:
            return None
        self.kbps = kbps
        return kbps
