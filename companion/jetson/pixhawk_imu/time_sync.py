"""Maps Pixhawk device time (us since boot, DRDY/DWT, jitter-free) onto the Jetson clock.

VIO needs IMU and camera stamps on the SAME clock. USB adds a variable, always-positive
latency (USB frames, the 2 ms firmware batching, Linux scheduling), so for every packet:

    d = t_host_rx - t_dev = offset + latency,   latency >= 0

1. Envelope: the best offset estimate is the LOWER ENVELOPE of d, tracked as
       env <- min(d, env + max_drift * elapsed)
   (a low-latency sample pulls it down at once; it may only creep up at the maximum
   crystal drift rate, so latency spikes are ignored).
2. Slewing: the offset actually applied to the stamps moves towards `env` at most
   `slew_ppm` (default 1000 ppm = 1 ms per second) instead of jumping, so the published
   stamps stay smooth and STRICTLY INCREASING, which VIO estimators require.
   During the first `warmup_s` of a session (start-up / after a reboot) the applied
   offset follows the envelope directly, so a latency spike on the very first packet
   cannot bias the stamps for long; afterwards only a gross error (> step_s) steps.
"""


class DeviceClockSync:
    def __init__(self, max_drift_ppm=100.0, slew_ppm=1000.0, step_s=0.05, reset_gap_s=2.0,
                 warmup_s=2.0):
        self.max_drift = max_drift_ppm * 1e-6
        self.slew = slew_ppm * 1e-6
        self.step_s = step_s
        self.reset_gap_s = reset_gap_s
        self.warmup_s = warmup_s
        self._session_start = None
        self.env = None
        self.offset = None            # applied offset
        self._last_dev = None
        self._last_host = None
        self._last_out = None
        self.resets = 0

    def update(self, t_dev_s, t_host_rx_s):
        """Feed one packet; returns the host-clock stamp for t_dev_s (strictly increasing
        unless the device rebooted)."""
        d = t_host_rx_s - t_dev_s
        rebooted = self._last_dev is not None and t_dev_s < self._last_dev
        gap = self._last_host is not None and (t_host_rx_s - self._last_host) > self.reset_gap_s
        if self.env is None or rebooted or gap:
            if self.env is not None:
                self.resets += 1
            self.env = d
            self.offset = d
            self._last_out = None
            self._session_start = t_dev_s
        else:
            elapsed = max(0.0, t_dev_s - self._last_dev)
            self.env = min(d, self.env + self.max_drift * elapsed)
            err = self.env - self.offset
            if abs(err) > self.step_s or (t_dev_s - self._session_start) < self.warmup_s:
                self.offset = self.env                 # gross error: step
            else:
                lim = self.slew * elapsed
                self.offset += max(-lim, min(lim, err))
        self._last_dev = t_dev_s
        self._last_host = t_host_rx_s
        out = t_dev_s + self.offset
        if self._last_out is not None and out <= self._last_out:
            out = self._last_out + 1e-6                # never go backwards
        self._last_out = out
        return out
