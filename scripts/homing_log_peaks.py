#!/usr/bin/env python3
# Summarise a log_homing_data CSV: how hard the toolhead shook while
# travelling versus how hard it hit the end stop.
#
# usage: scripts/homing_log_peaks.py /tmp/adxl_homing-x-*.csv
#
# A good tap_thresh sits between the two peaks: above the travel noise so
# the move doesn't stop early, and below the impact so the hit is
# detected. The ADXL345 compares each of its axes against the threshold,
# so the script reports the largest single-axis value, with the static
# (gravity) part of each axis removed. Treat the result as a starting
# point and confirm it on the machine (TESTING.md, phase 3).
import sys

IMPACT_WINDOW = 0.15  # seconds before the impact peak that count as "impact"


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
    offsets = [median([r[i] for r in rows]) for i in (1, 2, 3)]

    def peak(r):
        return max(abs(r[i] - offsets[i - 1]) for i in (1, 2, 3))

    peaks = [peak(r) for r in rows]
    impact_idx = max(range(len(rows)), key=lambda i: peaks[i])
    impact_time = rows[impact_idx][0]
    travel = [p for r, p in zip(rows, peaks)
              if r[0] < impact_time - IMPACT_WINDOW]
    travel_peak = max(travel) if travel else 0.0
    impact_peak = peaks[impact_idx]
    lines = [
        "%s: %d samples over %.2fs" % (path, len(rows), rows[-1][0] - rows[0][0]),
        "  travel noise peak: %8.0f mm/s^2" % (travel_peak,),
        "  impact peak:       %8.0f mm/s^2 (at +%.3fs)"
        % (impact_peak, impact_time - rows[0][0]),
    ]
    if travel and impact_peak > travel_peak * 1.5:
        low, high = travel_peak * 1.3, impact_peak * 0.7
        lines.append("  suggested tap_thresh window: %.0f - %.0f" % (low, high))
    else:
        lines.append(
            "  impact is not clearly above travel noise: lower the homing"
            " speed or acceleration, or check that the ADXL is rigidly mounted"
        )
    return "\n".join(lines)


def main():
    if len(sys.argv) < 2:
        sys.stderr.write(__doc__ if __doc__ else "usage: %s CSV...\n" % sys.argv[0])
        return 1
    for path in sys.argv[1:]:
        print(summarise(path))
    return 0


if __name__ == "__main__":
    sys.exit(main())
