#!/usr/bin/env python3
# Replay a log_homing_data CSV through a model of the ADXL345's single-tap
# detector, to see when a given tap_thresh / tap_dur / tap_axes would have
# triggered. Nothing on the printer moves; use it to narrow down settings
# before trying them for real.
#
# usage: scripts/simulate_tap.py [--axes y,z] [--thresh 3000,4000,...]
#                                [--dur 0.005,0.01,0.02] CSV...
#
# The model: the largest raw reading (gravity included) on the chosen axes
# rises above the threshold and falls back below it within tap_dur. The
# tap fires at that falling edge. This is how the ADXL345 datasheet
# describes single taps, and the same model ADXL_TAP_CALIBRATE uses; it's
# a model, not the chip, so confirm the result on the machine.
#
# ADXL_TAP_CALIBRATE CSVs work too; their "# run" lines are skipped.
#
# CSV columns follow [adxl345] axes_map. Without one they are the chip's
# own axes, the same ones tap_axes uses.
import argparse

SETTLE_TIME = 0.3  # ignore the start of the log, while the logger settles


def load(path):
    rows = []
    with open(path) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            rows.append([float(v) for v in line.split(",")])
    return rows


def first_tap(rows, thresh, dur, axes, t_from):
    # Same model as ADXL_TAP_CALIBRATE: the largest enabled axis reading
    since = None
    for r in rows:
        t = r[0]
        if t < t_from:
            continue
        if max(abs(r[a + 1]) for a in axes) > thresh:
            if since is None:
                since = t
        elif since is not None:
            if t - since <= dur:
                return t
            since = None
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--axes", default="y,z",
                    help="chip axes taking part, as in tap_axes (default y,z)")
    ap.add_argument("--thresh", default="2500,3000,3500,4000,5000,6000,8000",
                    help="comma-separated tap_thresh values in mm/s^2")
    ap.add_argument("--dur", default="0.005,0.01,0.02",
                    help="comma-separated tap_dur values in seconds")
    opts = ap.parse_args()
    axes = sorted(set("xyz".index(a) for a in opts.axes.replace(",", "")))
    threshes = [float(v) for v in opts.thresh.split(",")]
    durs = [float(v) for v in opts.dur.split(",")]
    for path in opts.csv:
        rows = load(path)
        t0 = rows[0][0]
        print("%s: %.2fs, axes %s" % (path, rows[-1][0] - t0,
                                       ",".join("xyz"[a] for a in axes)))
        # Largest spike on the chosen axes, for orientation
        peak = max(rows, key=lambda r: max(abs(r[a + 1]) for a in axes))
        print("  largest reading %.0f mm/s^2 at +%.4fs"
              % (max(abs(peak[a + 1]) for a in axes), peak[0] - t0))
        print("  %8s  %s" % ("thresh", "  ".join(
            "dur %-7g" % d for d in durs)))
        for thresh in threshes:
            cells = []
            for d in durs:
                t = first_tap(rows, thresh, d, axes, t0 + SETTLE_TIME)
                cells.append("never      " if t is None
                             else "+%-10.4f" % (t - t0))
            print("  %8.0f  %s" % (thresh, " ".join(cells)))
        print("  A trigger well before the real contact means a false stop;"
              " 'never' means it would hit the end and keep pushing.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
