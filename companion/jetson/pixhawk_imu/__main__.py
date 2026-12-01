"""Bench tool without ROS:  python3 -m pixhawk_imu [--port auto] [--rate 200] [--csv out.csv]

Prints rate / mean accel / mean gyro once per second and optionally records CSV
(t_host, t_dev, ax, ay, az, gx, gy, gz, temp, seq, flags) in the Xsens/ROS FLU frame.
"""

import argparse
import logging
import time

from .driver import PixhawkImu


def main():
    ap = argparse.ArgumentParser(description="Pixhawk 2.4.8 IMU over USB (Xsens replacement)")
    ap.add_argument("--port", default="auto", help="/dev/ttyACM0, /dev/pixhawk_imu or auto")
    ap.add_argument("--rate", type=int, default=200, help="100/200/250/500/1000 Hz")
    ap.add_argument("--frame", default="flu", choices=["flu", "frd"])
    ap.add_argument("--csv", default=None, help="record samples to this CSV file")
    ap.add_argument("--seconds", type=float, default=0, help="stop after N seconds (0 = run)")
    a = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    csv = open(a.csv, "w") if a.csv else None
    if csv:
        csv.write("t_host,t_dev,ax,ay,az,gx,gy,gz,temp_c,seq,flags\n")
    acc_sum = [0.0, 0.0, 0.0]
    gyr_sum = [0.0, 0.0, 0.0]
    count = [0]

    def on_sample(s):
        for i in range(3):
            acc_sum[i] += s.acc[i]
            gyr_sum[i] += s.gyr[i]
        count[0] += 1
        if csv:
            csv.write("%.6f,%.6f,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.2f,%d,%d\n" % (
                s.t, s.t_dev, s.acc[0], s.acc[1], s.acc[2], s.gyr[0], s.gyr[1], s.gyr[2],
                s.temp_c, s.seq, s.flags))

    imu = PixhawkImu(port=a.port, rate_hz=a.rate, frame=a.frame)
    imu.add_callback(on_sample)
    imu.start()
    t0 = time.time()
    try:
        while a.seconds <= 0 or time.time() - t0 < a.seconds:
            time.sleep(1.0)
            n = count[0]
            st = imu.stats()
            if n:
                am = [v / n for v in acc_sum]
                gm = [v / n for v in gyr_sum]
                print("%4d Hz | acc [%+6.2f %+6.2f %+6.2f] m/s2 | gyr [%+7.4f %+7.4f %+7.4f] rad/s"
                      " | lost %d crc %d" % (n, am[0], am[1], am[2], gm[0], gm[1], gm[2],
                                              st["lost"], st["crc_errors"]))
            else:
                print("waiting for Pixhawk... connected=%s" % st["connected"])
            for i in range(3):
                acc_sum[i] = gyr_sum[i] = 0.0
            count[0] = 0
    except KeyboardInterrupt:
        pass
    finally:
        imu.stop()
        if csv:
            csv.close()


if __name__ == "__main__":
    main()
