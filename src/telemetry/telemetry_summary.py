#!/usr/bin/env python3
"""
AutoTrack AI - Telemetri ozeti (FR-26)
Sorumlu: Meryem Nur Kocak

Bir surusun CSV dosyasini okuyup kisa bir ozet yazar:
  - Toplam sure, her modda gecen sure
  - Kac kez mod degisti
  - Her duruş (STOP): ne zaman basladi, kac saniye surdu, sebebi ne

Kullanim:
    python3 telemetry_summary.py ~/autotrack_logs/run_2026-11-20_143000.csv
ROS gerektirmez; Mac'te de calisir.
"""

import csv
import sys
from collections import OrderedDict


def summarize(path: str) -> dict:
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return {"duration_s": 0.0, "time_in_state": {}, "changes": 0, "stops": []}

    times = [float(r["t_s"]) for r in rows]
    states = [r["state"] or "?" for r in rows]

    time_in_state = OrderedDict()
    for i in range(len(rows) - 1):
        dt = times[i + 1] - times[i]
        time_in_state[states[i]] = time_in_state.get(states[i], 0.0) + dt

    changes = sum(1 for i in range(1, len(rows)) if states[i] != states[i - 1])

    stops = []
    i = 0
    while i < len(rows):
        if states[i] == "STOP":
            start = i
            while i + 1 < len(rows) and states[i + 1] == "STOP":
                i += 1
            end_t = times[i + 1] if i + 1 < len(rows) else times[i]
            stops.append({
                "start_s": times[start],
                "duration_s": round(end_t - times[start], 3),
                "reason": rows[start]["reasons"],
            })
        i += 1

    return {
        "duration_s": round(times[-1] - times[0], 3),
        "time_in_state": {k: round(v, 3) for k, v in time_in_state.items()},
        "changes": changes,
        "stops": stops,
    }


def main():
    if len(sys.argv) != 2:
        print("Kullanim: python3 telemetry_summary.py <dosya.csv>")
        sys.exit(1)
    s = summarize(sys.argv[1])
    print("Toplam sure: %.1f sn   Mod degisimi: %d" % (s["duration_s"], s["changes"]))
    print("Modlarda gecen sure:")
    for k, v in s["time_in_state"].items():
        print("  %-16s %6.1f sn" % (k, v))
    print("Duruslar (%d):" % len(s["stops"]))
    for st in s["stops"]:
        print("  %7.1f sn'de, %5.1f sn: %s" % (st["start_s"], st["duration_s"], st["reason"]))


if __name__ == "__main__":
    main()
