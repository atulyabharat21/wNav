#!/usr/bin/env python3
import csv
import os
from collections import defaultdict
import numpy as np

log_path = os.path.expanduser('~/wnav_runs.csv')
rows_by_mode = defaultdict(list)

with open(log_path, newline='') as f:
    for r in csv.DictReader(f):
        # Filter out return-to-start legs if you used bench_sim.py (planned_m > 1.5)
        rows_by_mode[r['mode']].append({
            'success': r['result'] == 'success',
            'time_s': float(r['time_s']),
            'planned_m': float(r['planned_m']),
            'driven_m': float(r['driven_m']),
            'min_range_m': float(r['min_range_m']),
        })

for mode, runs in rows_by_mode.items():
    ok = [r for r in runs if r['success']]
    succ_rate = len(ok) / len(runs) * 100.0
    pace = np.mean([r['planned_m'] / r['time_s'] for r in ok]) if ok else 0.0
    route = np.mean([r['driven_m'] / r['planned_m'] for r in ok]) if ok else 0.0
    min_r = np.min([r['min_range_m'] for r in runs])
    near_miss = sum(r['min_range_m'] <= 0.30 for r in runs)

    print(f"=== Mode: {mode} ({len(runs)} runs) ===")
    print(f"  Success rate : {succ_rate:.1f}% ({len(ok)}/{len(runs)})")
    print(f"  Avg Pace     : {pace:.2f} m/s")
    print(f"  Avg Route    : {route:.2f} (target: 1.0 - 1.1)")
    print(f"  Min Clearance: {min_r:.2f} m (near-misses <=0.30m: {near_miss})")
