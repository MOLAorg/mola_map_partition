#!/usr/bin/env python3
# Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
#                         and individual contributors.
# SPDX-License-Identifier: GPL-3.0
"""Ground-truth room labels of the keyframes of a run on an MVSim benchmark world.

The rooms are those of the world generators (doors and walls as built), looked
up at the ground-truth position of each keyframe (by timestamp):

  mvsim_room_labels.py WORLD GT.tum KEYFRAMES.tum OUT.csv

WORLD: apartment_building, office or stairwell. KEYFRAMES.tum: the keyframe
times in the first column (e.g. the mapper's TUM output). OUT.csv:
`keyframe_index,label`; `-` where the position is in no room (e.g. a doorway).
"""
import bisect
import sys


def read_tum(path):
    rows = []
    with open(path) as f:
        for line in f:
            p = line.split()
            if len(p) >= 4 and not line.startswith("#"):
                rows.append((float(p[0]), float(p[1]), float(p[2]), float(p[3])))
    return rows


def storey(z, h0, height, floors):
    """Storey index, or None between storeys (stairs)."""
    k = round((z - h0) / height)
    if 0 <= k < floors and abs(z - h0 - k * height) < 0.45:
        return k
    return None


def apartment_building(x, y, z, h0):
    if abs(x) > 10.0 or abs(y) > 7.0:
        return "street" if z - h0 < 0.5 else "-"
    k = storey(z, h0, 3.0, 3)
    if abs(x) < 2.0:
        return f"core{k}" if k is not None else "stairs"
    if k is None:
        return "-"
    side = "E" if x > 0 else "W"
    ax = abs(x)
    if y < -0.5:
        room = "living"
    elif 5.3 <= ax <= 6.6:
        room = "corridor"
    elif ax < 5.3:
        room = "bed2" if y < 2.5 else "bath"
    else:
        room = "bed1" if y < 3.5 else "kitchen"
    return f"{k}{side}_{room}"


def office(x, y, z, h0):
    if abs(x) > 30.0 or abs(y) > 15.0:
        return "outside"
    if x >= 20.0:
        return "lobby"
    if abs(y) < 1.1:
        return "corridor"
    k = int((x + 30.0) // 6.25)
    side = "N" if y > 0 else "S"
    if side == "N" and k in (2, 3):
        k = 23  # partition removed: one open-plan room
    if side == "N" and k in (5, 6):
        k = 56
    return f"room{side}{k}"


def stairwell(x, y, z, h0):
    if abs(x) > 15.0 or abs(y) > 8.0:
        return "outside"
    k = storey(z, h0, 3.5, 3)
    if 7.5 <= x <= 14.4 and abs(y) < 2.2:
        return f"stairs{k}" if k is not None else "stairs"
    if k is None:
        return "-"
    if x < 7.5 and abs(y) < 1.25:
        return f"{k}_corridor"
    side = "N" if y > 0 else "S"
    if x >= 7.5:
        return f"{k}_east{side}"
    return f"{k}_room{side}{int((x + 15.0) // 7.5)}"


WORLDS = {"apartment_building": apartment_building, "office": office, "stairwell": stairwell}


def main():
    if len(sys.argv) != 5 or sys.argv[1] not in WORLDS:
        sys.exit(__doc__)
    label = WORLDS[sys.argv[1]]
    gt = read_tum(sys.argv[2])
    times = [r[0] for r in gt]
    h0 = gt[0][3]
    kfs = read_tum(sys.argv[3])
    with open(sys.argv[4], "w") as out:
        for i, (t, *_rest) in enumerate(kfs):
            j = bisect.bisect_left(times, t)
            j = min(range(max(0, j - 1), min(len(gt), j + 1)), key=lambda m: abs(times[m] - t))
            _, x, y, z = gt[j]
            out.write(f"{i},{label(x, y, z, h0)}\n")


if __name__ == "__main__":
    main()
