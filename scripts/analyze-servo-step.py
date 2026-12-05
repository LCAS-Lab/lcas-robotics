#!/usr/bin/env python3
"""Estimate step-response metrics from LCAS Servo feedback traces."""

import csv
import math
import sys
import statistics
from pathlib import Path
from bisect import bisect_left, bisect_right

COMMAND = 0.05
STEP_END = 1.98
WINDOW = 0.06
DT = 0.005


def slope(t, q):
    mt = statistics.mean(t)
    mq = statistics.mean(q)

    den = sum((x - mt)**2 for x in t)

    if den <= 0:
        return float("nan")

    return sum(
        (x - mt) * (y - mq)
        for x, y in zip(t, q)
    ) / den


def analyze(directory):
    path = directory / "feedback_trace.csv"

    with path.open() as f:
        rows = list(csv.DictReader(f))

    t = [float(r["time_s"]) for r in rows]
    q = [float(r["shoulder_joint"]) for r in rows]

    assert len(t) > 100
    assert all(math.isfinite(x) for x in t + q)
    assert all(b >= a for a, b in zip(t, t[1:]))

    # Estimate steady-state velocity directly from position.
    indices = [
        i for i, x in enumerate(t)
        if 0.5 <= x <= 1.75
    ]

    steady = slope(
        [t[i] for i in indices],
        [q[i] for i in indices]
    )

    assert steady > 0

    # Local linear regression: position -> velocity.
    trace = []

    start = max(-0.2, t[0] + WINDOW / 2)
    end = min(2.9, t[-1] - WINDOW / 2)

    for k in range(int((end - start) / DT) + 1):
        tc = start + k * DT

        lo = bisect_left(t, tc - WINDOW / 2)
        hi = bisect_right(t, tc + WINDOW / 2)

        if hi - lo < 5:
            continue

        v = slope(t[lo:hi], q[lo:hi])

        if math.isfinite(v):
            trace.append((tc, v))

    active = [
        (x, v) for x, v in trace
        if -0.03 <= x <= 1.75
    ]

    def crossing(level):
        for (ta, va), (tb, vb) in zip(active, active[1:]):
            if va < level <= vb and vb > va:
                return ta + (
                    (level - va) / (vb - va)
                ) * (tb - ta)
        return float("nan")

    t10 = crossing(0.1 * steady)
    t90 = crossing(0.9 * steady)

    peak = max(v for x, v in active)

    # Settling requires remaining within the band
    # through the rest of the active analysis window.
    settling = float("nan")

    for i, (x, v) in enumerate(active):
        if x < 0 or 1.75 - x < 0.2:
            continue

        if all(
            abs(vv - steady) <= 0.05 * steady
            for _, vv in active[i:]
        ):
            settling = x
            break

    post = [
        (x, v) for x, v in trace
        if x >= STEP_END
    ]

    stop = float("nan")

    for i, (x, v) in enumerate(post):
        if post[-1][0] - x < 0.2:
            continue

        if all(
            abs(vv) <= 0.05 * steady
            for _, vv in post[i:]
        ):
            stop = x - STEP_END
            break

    with (directory / "step_response.csv").open(
        "w", newline=""
    ) as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", "velocity_rad_s"])
        writer.writerows(trace)

    print("\n===", directory.name, "===")
    print("Feedback samples:", len(t))
    print("Steady-state velocity [rad/s]:", steady)
    print("DC gain:", steady / COMMAND)
    print("10% crossing [s]:", t10)
    print("90% crossing [s]:", t90)
    print("Rise time [s]:", t90 - t10)
    print("Settling time [s]:", settling)
    print("Peak velocity [rad/s]:", peak)
    print("Overshoot [%]:",
          max(0.0, 100 * (peak / steady - 1)))
    print("Estimated stopping time [s]:", stop)
    print("PASS: Step response CSV generated")


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        analyze(Path(arg))
