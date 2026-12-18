#!/usr/bin/env python3
"""Verify the loiter -> sweep -> return -> land mission from the CSV log."""
import csv
import math
import os
import sys

path = (
    sys.argv[1]
    if len(sys.argv) > 1
    else os.path.join(os.environ.get("GZ_LOG_DIR", "/opt/gazebo-rs/logs"), "px4_sitl.csv")
)
rows = list(csv.DictReader(open(path)))


def f(r, k):
    try:
        return float(r[k])
    except (KeyError, ValueError):
        return float("nan")


data = []
for r in rows:
    data.append({
        "t": f(r, "time_s"),
        "n": f(r, "pos_n_m"),
        "e": f(r, "pos_e_m"),
        "alt": f(r, "alt_rel_m"),
        "ground": f(r, "on_ground"),
        "armed": f(r, "armed"),
    })
data = [d for d in data if all(math.isfinite(d[k]) for k in ("t", "n", "e", "alt"))]
print(f"rows: {len(data)}, duration: {data[-1]['t'] - data[0]['t']:.1f} s")

max_alt = max(data, key=lambda d: d["alt"])
print(f"max alt_rel: {max_alt['alt']:.1f} m at t={max_alt['t']:.1f}")

air = [d for d in data if d["alt"] > 1.0]

# Sweep window: starts when the aircraft reaches the first lane's entry corner
# near (20, -30) m (the loiter circle r=20 can never reach that corner), and
# ends at the last lane's far corner near (80, +30) m before returning home.
entry = [d for d in air if d["t"] > 30.0 and d["n"] > 17.0 and d["e"] < -27.0]
exit_corner = [d for d in air if d["n"] > 78.0 and d["e"] > 27.0]
if entry and exit_corner:
    t_start = entry[0]["t"]
    t_end = exit_corner[-1]["t"]
    sweep = [d for d in air if t_start <= d["t"] <= t_end]
else:
    t_start = t_end = float("inf")
    sweep = []

print(f"sweep samples: {len(sweep)}")
if sweep:
    print(f"sweep n range: {min(d['n'] for d in sweep):.1f}..{max(d['n'] for d in sweep):.1f} m")
    print(f"sweep e range: {min(d['e'] for d in sweep):.1f}..{max(d['e'] for d in sweep):.1f} m")
    print(f"sweep t range: {sweep[0]['t']:.1f}..{sweep[-1]['t']:.1f} s "
          f"({sweep[-1]['t'] - sweep[0]['t']:.1f} s)")
    # Lanes expected at n = 20, 35, 50, 65, 80 (tolerance 4 m).
    expected = [20.0 + 15.0 * i for i in range(5)]
    lane_ok = []
    for n0 in expected:
        near = [d for d in sweep if abs(d["n"] - n0) <= 4.0]
        e_span = (max(d["e"] for d in near) - min(d["e"] for d in near)) if near else 0.0
        lane_ok.append((n0, len(near), e_span))
    for n0, cnt, span in lane_ok:
        print(f"  lane n~{n0:4.0f} m: samples={cnt:4d} e_span={span:5.1f} m "
              f"{'OK' if cnt > 20 and span > 45 else 'MISSING'}")
    lanes_ok = sum(1 for _, cnt, span in lane_ok if cnt > 20 and span > 45)
    print(f"lanes covered: {lanes_ok}/5")
    # 10 m grid cells visited (efficiency of the lawnmower coverage).
    cells = {(int(d["n"] // 10), int(d["e"] // 10)) for d in sweep}
    print(f"10 m grid cells visited: {len(cells)}")

# Loiter rows: before sweep, high altitude, on/near the r=20 m circle.
loiter = [d for d in air
          if d["t"] <= t_start and d["alt"] > 15.0
          and math.hypot(d["n"], d["e"]) <= 24.5]
if loiter:
    radii = sorted(math.hypot(d["n"], d["e"]) for d in loiter)
    print(f"loiter samples: {len(loiter)} t {loiter[0]['t']:.1f}..{loiter[-1]['t']:.1f} s, "
          f"radius median {radii[len(radii) // 2]:.1f} m, max {radii[-1]:.1f} m")

# Return to home: rows descending after the sweep should stay near home.
tail = [d for d in air if d["t"] > t_end and d["alt"] < 19.0]
if tail:
    hr = [math.hypot(d["n"], d["e"]) for d in tail]
    print(f"descent after sweep: {len(tail)} samples, horizontal distance to home "
          f"max {max(hr):.1f} m, median {sorted(hr)[len(hr) // 2]:.1f} m")

last = data[-1]
print(f"final row: alt={last['alt']:.2f} m, dist_home={math.hypot(last['n'], last['e']):.2f} m, "
      f"on_ground={last['ground']:.0f}, armed={last['armed']:.0f}")

# Flight path length (horizontal).
length = 0.0
for a, b in zip(air, air[1:]):
    length += math.hypot(b["n"] - a["n"], b["e"] - a["e"])
print(f"horizontal path length: {length:.0f} m")
