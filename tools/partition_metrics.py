#!/usr/bin/env python3
# Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
#                         and individual contributors.
# SPDX-License-Identifier: GPL-3.0
"""Metrics of a place partition of a keyframe map.

Compares the keyframe places of a partition (a CSV from mola-map-partition-replay:
`keyframe,place,flags`) with another partition (e.g. `sm-cli partition` on the
final map, `--offline` of the same tool) and/or with ground-truth labels (one per
keyframe, e.g. rooms), and summarizes the per-update stats of a run (CPU, label
churn).

Usage:
  partition_metrics.py --live places.csv [--offline offline.csv] [--labels gt.csv]
                       [--stats stats.csv] [--json out.json]

  The places.csv of a live run comes from the simplemap the mapper saved:
  mola-map-partition-replay OUT --places-from map.simplemap

  gt.csv: one line per keyframe, `keyframe_index,label` (labels are any string;
  keyframes labeled `-` are left out).
"""
import argparse
import csv
import json
import sys
from collections import Counter, defaultdict

def load_partition(path):
    """Place of each keyframe, by keyframe index (keyframes without a place,
    e.g. in a live map, are left out)."""
    labels = {}
    flags = {}
    with open(path) as f:
        for row in csv.DictReader(f):
            labels[int(row["keyframe"])] = int(row["place"])
            flags[int(row["place"])] = int(row["flags"])
    return {"labels": labels, "flags": list(flags.values()), "submaps": len(flags)}


def comb2(n):
    return n * (n - 1) / 2.0


def ari(a, b):
    """Adjusted Rand index of two labelings of the same items."""
    n = len(a)
    if n < 2:
        return 1.0
    index = sum(comb2(v) for v in Counter(zip(a, b)).values())
    ea = sum(comb2(v) for v in Counter(a).values())
    eb = sum(comb2(v) for v in Counter(b).values())
    expected = ea * eb / comb2(n)
    maximum = 0.5 * (ea + eb)
    if maximum == expected:
        return 1.0
    return (index - expected) / (maximum - expected)


def purity(a, b):
    """Share of the items whose label in b is the majority one of their group in a."""
    groups = defaultdict(Counter)
    for x, y in zip(a, b):
        groups[x][y] += 1
    return sum(c.most_common(1)[0][1] for c in groups.values()) / max(1, len(a))


def compare(a, b):
    return {"ari": ari(a, b), "purity": purity(a, b), "inverse_purity": purity(b, a),
            "groups_a": len(set(a)), "groups_b": len(set(b))}


def percentile(v, q):
    if not v:
        return 0.0
    s = sorted(v)
    return s[min(len(s) - 1, int(q * len(s)))]


def summarize_stats(path):
    with open(path) as f:
        # Lines before the first keyframe have no data time:
        rows = [r for r in csv.DictReader(f) if float(r["data_time"]) > 1.0]
    if not rows:
        return {}
    t0 = float(rows[0]["data_time"])
    t1 = float(rows[-1]["data_time"])
    minutes = max(1e-9, (t1 - t0) / 60.0)
    body = rows[:-1] if len(rows) > 1 else rows  # the last line is the final pass
    if "update_ms" in rows[0]:
        cpu = [float(r["update_ms"]) for r in body]
    else:
        cpu = [float(r["work_ms"]) + float(r["cut_ms"]) for r in body]
    out = {
        "updates": len(body),
        "data_minutes": minutes,
        "cpu_mean_ms": sum(cpu) / max(1, len(cpu)),
        "cpu_p50_ms": percentile(cpu, 0.5),
        "cpu_p99_ms": percentile(cpu, 0.99),
        "cpu_max_ms": max(cpu) if cpu else 0.0,
        "node_changes_per_min": sum(int(r["node_changes"]) for r in rows) / minutes,
        "kf_changes_per_min": sum(int(r["kf_changes"]) for r in rows) / minutes,
        "closed_kf_changes": sum(int(r["closed_kf_changes"]) for r in rows),
        "flip_backs": sum(int(r.get("flip_backs", 0) or 0) for r in rows),
        "placement_delay_max_s": max((float(r.get("place_delay_max", 0) or 0) for r in body),
                                     default=0.0),
        "final_places": int(rows[-1]["places"]),
        "final_unclear": int(rows[-1]["unclear"]),
        "max_pending": max(int(r["pending"]) for r in rows),
    }
    if "wall_time" in rows[0]:
        w0 = float(rows[0]["wall_time"])
        w1 = float(rows[-1]["wall_time"])
        if w1 > w0:
            out["wall_minutes"] = (w1 - w0) / 60.0
            out["cpu_share"] = sum(float(r["update_ms"]) for r in rows) / 1e3 / (w1 - w0)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--live", required=True)
    ap.add_argument("--offline")
    ap.add_argument("--labels")
    ap.add_argument("--stats")
    ap.add_argument("--json")
    args = ap.parse_args()

    live = load_partition(args.live)
    out = {"keyframes": len(live["labels"]), "places": live["submaps"]}
    if live["flags"]:
        out["unclear_places"] = sum(1 for f in live["flags"] if f & 1)
    if args.offline:
        off = load_partition(args.offline)
        keys = sorted(set(live["labels"]) & set(off["labels"]))
        if not keys:
            sys.exit("The two partitions have no keyframe in common")
        out["vs_offline"] = compare([live["labels"][k] for k in keys],
                                    [off["labels"][k] for k in keys])
        out["vs_offline"]["keyframes"] = len(keys)
    if args.labels:
        gt = {}
        with open(args.labels) as f:
            for row in csv.reader(f):
                if len(row) >= 2 and row[0].strip().isdigit() and row[1].strip() != "-":
                    gt[int(row[0])] = row[1].strip()
        keys = sorted(k for k in gt if k in live["labels"])
        out["vs_labels"] = compare([live["labels"][k] for k in keys], [gt[k] for k in keys])
        out["vs_labels"]["keyframes"] = len(keys)
    if args.stats:
        out["stats"] = summarize_stats(args.stats)
    text = json.dumps(out, indent=2)
    print(text)
    if args.json:
        with open(args.json, "w") as f:
            f.write(text + "\n")


if __name__ == "__main__":
    main()
