#!/usr/bin/env python3
# Summarise a log_homing_data CSV: how hard the toolhead shook while
# travelling versus how hard it hit the end stop, per accelerometer axis.
#
# usage: scripts/homing_log_peaks.py /tmp/adxl_homing-x-*.csv
#
# The ADXL345 compares each axis's raw reading, gravity included, against
# tap_thresh. So this reports raw values, and marks the axis gravity is on.
# With the plugin's default tap_axes (auto), X/Y homing leaves that axis
# out, and a good tap_thresh sits between the travel noise and the impact
# on the remaining axes. Treat the result as a starting point and confirm
# it on the machine (TESTING.md, phase 3).
#
# The CSV columns follow [adxl345] axes_map. Without an axes_map, they are
# the chip's own axes, the same ones tap_axes uses.
import sys

GRAVITY = 9806.65
IMPACT_WINDOW = 0.05  # seconds either side of the impact
SETTLE_TIME = 0.3  # skip the start of the log (logger and motors settling)


def load(path):
    rows = []
    with open(path) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            rows.append([float(v) for v in line.split(",")])
    return rows


def median(values):
    s = sorted(values)
    return s[len(s) // 2]


def summarise(path):
    rows = load(path)
    if len(rows) < 10:
        return "%s: only %d samples, nothing to analyse" % (path, len(rows))
    t0 = rows[0][0]
    static = [median([r[i] for r in rows]) for i in (1, 2, 3)]
    gravity = [abs(s) >= 0.5 * GRAVITY for s in static]
    others = [i for i in range(3) if not gravity[i]] or [0, 1, 2]
    # The impact is the largest swing away from rest on a non-gravity axis
    impact = max(rows, key=lambda r: max(abs(r[i + 1] - static[i])
                                         for i in others))
    impact_time = impact[0]
    lines = ["%s: %d samples over %.2fs, impact at +%.3fs"
             % (path, len(rows), rows[-1][0] - t0, impact_time - t0)]
    travel_peak = impact_peak = 0.0
    for i, name in enumerate("xyz"):
        travel = [abs(r[i + 1]) for r in rows
                  if t0 + SETTLE_TIME < r[0] < impact_time - IMPACT_WINDOW]
        near = [abs(r[i + 1]) for r in rows
                if abs(r[0] - impact_time) <= IMPACT_WINDOW]
        t_max = max(travel) if travel else 0.0
        i_max = max(near)
        lines.append("  %s: at rest %7.0f  travel max %7.0f  impact max %7.0f%s"
                     % (name, static[i], t_max, i_max,
                        "  <- gravity axis" if gravity[i] else ""))
        if i in others:
            travel_peak = max(travel_peak, t_max)
            impact_peak = max(impact_peak, i_max)
    used = ",".join("xyz"[i] for i in others)
    if impact_peak > travel_peak * 1.5 and travel_peak > 0:
        lines.append("  tap_axes %s: suggested tap_thresh window %.0f - %.0f"
                     % (used, travel_peak * 1.3, impact_peak * 0.7))
    else:
        lines.append(
            "  tap_axes %s: impact (%.0f) is not clearly above travel noise"
            " (%.0f). If the move stopped before reaching the end, this log"
            " has no real impact in it. Otherwise lower the homing speed or"
            " acceleration, or check the ADXL is rigidly mounted."
            % (used, impact_peak, travel_peak))
    return "\n".join(lines)


def main():
    if len(sys.argv) < 2:
        sys.stderr.write("usage: %s CSV...\n" % (sys.argv[0],))
        return 1
    for path in sys.argv[1:]:
        print(summarise(path))
    return 0


if __name__ == "__main__":
    sys.exit(main())
