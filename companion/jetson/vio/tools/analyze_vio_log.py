"""Summarise a per-frame VIO log (vio_log.csv written by main_vio / run_vio --log-csv).

    python3 tools/analyze_vio_log.py vio_log.csv [--plot out.png]

Prints frame rate, IMU latency, how often the camera constrained the filter, and every
episode where vision was lost (with the likely reason), so a bad run can be explained
without guessing."""

import argparse
import csv
import math
import sys


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    out = []
    for r in rows:
        out.append({k: (float(v) if v not in ("", "nan") else math.nan) for k, v in r.items()})
    return out


def pct(n, d):
    return 100.0 * n / d if d else 0.0


def median(xs):
    xs = sorted(x for x in xs if not math.isnan(x))
    return xs[len(xs) // 2] if xs else math.nan


def episodes(rows):
    eps, start = [], None
    for i, r in enumerate(rows):
        if r["vision_ok"] == 0 and start is None:
            start = i
        elif r["vision_ok"] == 1 and start is not None:
            eps.append((start, i - 1))
            start = None
    if start is not None:
        eps.append((start, len(rows) - 1))
    return eps


def reason(rows, a, b):
    seg = rows[max(0, a - 10):b + 1]
    feat = median([r["n_feat"] for r in seg])
    depth = median([r["n_depth"] for r in seg])
    inl = median([r["n_inliers"] for r in seg if r["n_inliers"] >= 0])
    rej = seg[-1]["rgbd_rej"] - seg[0]["rgbd_rej"]
    if feat < 15:
        return "it dac trung (%d): canh thieu van / mo / toi" % feat
    if depth < 6:
        return ("hau het dac trung KHONG co do sau (%d/%d): vat qua gan (< 0.5 m) hoac qua xa, "
                "hoac camera khong phai Xtion" % (depth, feat))
    if rej > 0:
        return ("co do sau (%d) nhung cap nhat bi TU CHOI (%d): sai xoay camera-IMU "
                "(--cam-imu-preset / --xsens-axes / --extrinsic-rpy) hoac lech thoi gian" % (depth, rej))
    if not math.isnan(inl) and inl < 6:
        return "PnP it inlier (%d): chuyen dong qua nhanh / nhoe" % inl
    return "khong ro: xem cot rgbd_used_frame / msckf_used"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--plot", default=None)
    a = ap.parse_args()
    rows = load(a.csv)
    if not rows:
        sys.exit("log rong")
    n = len(rows)
    t0, t1 = rows[0]["t"], rows[-1]["t"]
    print("Khung: %d trong %.1f s -> %.1f FPS (median dt %.0f ms)" % (n, t1 - t0, (n - 1) / max(t1 - t0, 1e-9),
                                                                    1000 * median([r["dt_frame"] for r in rows[1:]])))
    print("IMU: median %d mau/khung, tre IMU so voi khung median %.0f ms" % (
        median([r["imu_n"] for r in rows]), 1000 * median([r["imu_lag_s"] for r in rows])))
    moving = [r for r in rows if r["stationary"] == 0]
    print("Dung yen (ZUPT): %.0f%% khung | dang di chuyen: %d khung" % (pct(n - len(moving), n), len(moving)))
    if moving:
        print("Khi di chuyen: median dac trung %d, co do sau %d, khung co cap nhat RGB-D %.0f%%" % (
            median([r["n_feat"] for r in moving]), median([r["n_depth"] for r in moving]),
            pct(sum(1 for r in moving if r["rgbd_used_frame"] > 0), len(moving))))
    last = rows[-1]
    print("Tong cap nhat: RGB-D dung %d / tu choi %d | MSCKF dung %d / tu choi %d | tu the tu choi %d | chan van toc %d" % (
        last["rgbd_used"], last["rgbd_rej"], last["msckf_used"], last["msckf_rej"], last["att_rej"],
        last["coast_updates"]))
    print("Van toc lon nhat: %.2f m/s | quang duong uoc luong: %.2f m" % (
        max(r["speed"] for r in rows),
        sum(math.dist((p["x"], p["y"], p["z"]), (q["x"], q["y"], q["z"])) for p, q in zip(rows, rows[1:]))))
    eps = episodes(rows)
    print("Mat thi giac: %d lan" % len(eps))
    for a_, b_ in eps:
        print("  khung %d-%d (t=%.1f..%.1f s, %.1f s): %s" % (a_, b_, rows[a_]["t"] - t0, rows[b_]["t"] - t0,
                                                         rows[b_]["t"] - rows[a_]["t"], reason(rows, a_, b_)))
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        t = [r["t"] - t0 for r in rows]
        fig, ax = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
        for k in ("x", "y", "z"):
            ax[0].plot(t, [r[k] for r in rows], label=k)
        ax[0].set_ylabel("vi tri [m]")
        ax[0].legend()
        ax[1].plot(t, [r["speed"] for r in rows], label="|v| [m/s]")
        ax[1].legend()
        ax[2].plot(t, [r["n_feat"] for r in rows], label="dac trung")
        ax[2].plot(t, [r["n_depth"] for r in rows], label="co do sau")
        ax[2].plot(t, [r["rgbd_used_frame"] for r in rows], label="RGB-D dung")
        ax[2].legend()
        ax[2].set_xlabel("t [s]")
        for x in ax:
            for a_, b_ in eps:
                x.axvspan(t[a_], t[b_], color="r", alpha=0.12)
            x.grid(alpha=0.3)
        fig.tight_layout()
        fig.savefig(a.plot, dpi=110)
        print("Do thi:", a.plot)


if __name__ == "__main__":
    main()
