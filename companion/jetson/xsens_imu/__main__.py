"""python3 -m xsens_imu [--port /dev/ttyUSB0] [--rate 100] [--no-config]
Prints Xsens samples at ~5 Hz plus link statistics (quick check on the Jetson)."""

import argparse
import logging
import math
import time

from .driver import XsensImu, find_xsens_port


def main():
    ap = argparse.ArgumentParser(description="Xsens MTi-3 direct USB reader")
    ap.add_argument("--port", default="auto")
    ap.add_argument("--rate", type=int, default=100)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--no-config", action="store_true", help="keep the output configuration stored in the MTi")
    ap.add_argument("--axes", choices=["esp32", "native"], default="esp32",
                    help="esp32: invert X,Z like the old ESP32 firmware; native: Xsens own frame")
    ap.add_argument("--seconds", type=float, default=0.0, help="stop after N s (0 = Ctrl+C)")
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(name)s: %(message)s")
    if a.port == "auto":
        print("auto-detected port:", find_xsens_port())
    imu = XsensImu(port=a.port, rate_hz=a.rate, baudrate=a.baud, configure=not a.no_config,
                   axis_invert=(True, False, True) if a.axes == "esp32" else (False, False, False))
    last = {"t": 0.0, "n": 0}

    def show(s):
        if s.t - last["t"] >= 0.2:
            last["t"] = s.t
            rpy = "R%+7.2f P%+7.2f Y%+7.2f" % s.rpy_deg if s.rpy_deg else "rpy n/a"
            print("t=%.3f seq=%s acc=[%+6.2f %+6.2f %+6.2f] |a|=%.2f gyr=[%+6.3f %+6.3f %+6.3f] %s"
                  % ((s.t, s.seq) + tuple(s.acc) + (math.sqrt(sum(v * v for v in s.acc)),) + tuple(s.gyr)
                     + (rpy,)))

    imu.add_callback(show)
    imu.start()
    t0 = time.time()
    try:
        while not a.seconds or time.time() - t0 < a.seconds:
            time.sleep(1.0)
            st = imu.stats()
            rate = st["samples"] - last["n"]
            last["n"] = st["samples"]
            print("-- %d Hz | %s" % (rate, st))
    except KeyboardInterrupt:
        pass
    imu.stop()


if __name__ == "__main__":
    main()
