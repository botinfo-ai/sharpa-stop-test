#!/usr/bin/env python3
"""Check the test's four grasp targets against Sharpa's published firmware limits, including the side-joint tables.

Usage: python check_firmware_limits.py <inputs folder> <Sharpa firmware-limits folder> <printout of sharpa_stop_measured.py>

Sharpa publishes two kinds of joint limits for the Wave hand (sharpa-robotics/sharpa-urdf-usd-xml @ d2db0b8,
wave_01/W01_firmware_joint_limits/):
  - joint_soft_limits.py: one fixed range per joint (HAND_SOFT_LIMIT_LOWER / _UPPER), which the folder's README says
    is "the same with the soft limits in firmware";
  - firmware_lookup_tables.py: for the six side (AA) joints, a range that depends on the angle of the bending (FE)
    joint beside it, one row per degree from -49 deg, applied by correct_joint_targets_with_lookup_tables() in
    joint_soft_limits.py.
sharpa_stop_measured.py keeps every grasp target inside the fixed ranges but does not apply the tables. This script
applies both to the four grasp targets, with each side joint's range read at its bending joint's target angle (the
pose the hand is commanded to). It reads Sharpa's files as text (ast), so it needs neither torch nor Sharpa's code.

The thumb targets come from the printout's GRASP lines (rounded to 4 decimals there); the finger targets are rebuilt
the way sharpa_stop_measured.py builds them (index and middle bending joints at 0.6 or 0.9 of their range end, every
other finger joint at 0, then clipped to the fixed firmware ranges). It assumes the model's actuator order is the
firmware's joint order, which the script checks by name for the six side joints.
"""
import ast
import os
import re
import sys

import mujoco
import numpy as np


def ast_values(path, names):
    tree = ast.parse(open(path, encoding="utf-8").read())
    found = {}
    for node in tree.body:
        if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
            key, val = node.target.id, node.value
        elif isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            key, val = node.targets[0].id, node.value
        else:
            continue
        if key in names and val is not None:
            found[key] = ast.literal_eval(val)
    missing = [n for n in names if n not in found]
    if missing:
        sys.exit("not found in %s: %s" % (path, missing))
    return found


def table_range(table, angle_rad, min_deg, step_deg):
    # Same interpolation as Sharpa's _interpolate_lookup_limits(), in plain Python.
    n = len(table)
    idx = (np.degrees(angle_rad) - min_deg) / step_deg
    if idx < 0:
        return table[0]
    if idx >= n - 1:
        return table[-1]
    lo_i = min(int(np.floor(idx)), n - 2)
    t = idx - lo_i
    return tuple(table[lo_i][k] * (1 - t) + table[lo_i + 1][k] * t for k in (0, 1))


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    inp, fw, printout = (os.path.abspath(a) for a in sys.argv[1:])
    mdir = os.path.join(inp, "menagerie", "sharpa_wave")
    src = open(os.path.join(mdir, "right_hand.xml")).read()
    src = src.replace('meshdir="assets/right/"', 'meshdir="%s"' % (os.path.join(mdir, "assets", "right") + "/"))
    m = mujoco.MjModel.from_xml_string(src)
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a) for a in range(m.nu)]
    lo_m, hi_m = m.actuator_ctrlrange[:, 0].copy(), m.actuator_ctrlrange[:, 1].copy()

    soft = ast_values(os.path.join(fw, "joint_soft_limits.py"),
                      ["HAND_SOFT_LIMIT_LOWER", "HAND_SOFT_LIMIT_UPPER", "LOOKUP_TABLE_MIN_ANGLE_DEG",
                       "LOOKUP_TABLE_ANGLE_STEP_DEG", "_LOOKUP_JOINTS"])
    fw_lo, fw_hi = np.array(soft["HAND_SOFT_LIMIT_LOWER"]), np.array(soft["HAND_SOFT_LIMIT_UPPER"])
    assert len(fw_lo) == len(fw_hi) == m.nu, (len(fw_lo), m.nu)
    pairs = soft["_LOOKUP_JOINTS"]
    tables = ast_values(os.path.join(fw, "firmware_lookup_tables.py"), sorted({t for _, _, t in pairs}))
    for j, partner, tname in pairs:
        side, bend = names[j], names[partner]
        assert side.endswith("_AA") and bend.endswith("_FE") and side[:-3] == bend[:-3], (side, bend, tname)
        assert tname.split("_")[0].lower() in side, (side, tname)

    grasps = []
    pat = re.compile(r"^GRASP \((0\.\d+), '([AB])'\) thumb q \[([^\]]+)\]")
    for line in open(printout, encoding="utf-8"):
        mt = pat.match(line)
        if mt:
            grasps.append((float(mt.group(1)), mt.group(2), [float(x) for x in mt.group(3).split(",")]))
    assert len(grasps) == 4, "expected 4 GRASP lines in %s, found %d" % (printout, len(grasps))

    th = [a for a, n in enumerate(names) if "thumb" in n]
    glo, ghi = np.maximum(lo_m, fw_lo), np.minimum(hi_m, fw_hi)
    worst = None
    on_fixed = 0
    all_in = True
    for f, key, thumb in grasps:
        q = np.zeros(m.nu)
        for a, n in enumerate(names):
            if ("index" in n or "middle" in n) and "AA" not in n:
                q[a] = f * (hi_m[a] if abs(hi_m[a]) >= abs(lo_m[a]) else lo_m[a])
        q = np.clip(q, glo, ghi)
        for i, a in enumerate(th):
            # The thumb search grid is np.linspace(range low, range high, 4) per joint; snap the rounded printout value
            # back to its exact grid point (the printout rounds to 4 decimals).
            grid = np.linspace(glo[a], ghi[a], 4)
            k = int(np.argmin(abs(grid - thumb[i])))
            assert abs(grid[k] - thumb[i]) <= 5.1e-5, (names[a], thumb[i], grid)
            q[a] = grid[k]
        out_soft = [names[a] for a in range(m.nu) if not (fw_lo[a] - 1e-6 <= q[a] <= fw_hi[a] + 1e-6)]
        on_fixed += sum(1 for a in range(m.nu) if min(abs(q[a] - fw_lo[a]), abs(q[a] - fw_hi[a])) <= 1e-6)
        all_in &= not out_soft
        print("FIRMWARE grasp (%g, %s) fixed soft limits: %s" % (f, key, ", ".join(out_soft) or "all 22 joints inside"))
        for j, partner, tname in pairs:
            t_lo, t_hi = table_range(tables[tname], q[partner], soft["LOOKUP_TABLE_MIN_ANGLE_DEG"],
                                     soft["LOOKUP_TABLE_ANGLE_STEP_DEG"])
            a_lo, a_hi = max(t_lo, fw_lo[j]), min(t_hi, fw_hi[j])
            inside = a_lo - 1e-6 <= q[j] <= a_hi + 1e-6
            all_in &= inside
            margin = min(q[j] - a_lo, a_hi - q[j])
            # Closest approach to a bound the table sets tighter than the fixed range (grid ends sit on fixed limits).
            tighter = ([q[j] - t_lo] if t_lo > fw_lo[j] + 1e-6 else []) + ([t_hi - q[j]] if t_hi < fw_hi[j] - 1e-6 else [])
            if tighter and (worst is None or min(tighter) < worst[0]):
                worst = (min(tighter), f, key, names[j], q[j], a_lo, a_hi, np.degrees(q[partner]))
            print("FIRMWARE grasp (%g, %s) %-20s target %+.4f | %s at %+.4f rad (%.1f deg) | allowed [%+.4f, %+.4f] "
                  "| %s, margin %.4f" % (f, key, names[j], q[j], names[partner], q[partner], np.degrees(q[partner]),
                                         a_lo, a_hi, "inside" if inside else "OUTSIDE", margin))
    print("FIRMWARE joint targets exactly on a fixed soft limit (inside, at the edge), of %d:" % (4 * m.nu), on_fixed)
    print("FIRMWARE closest to a side-joint table bound: %.4f rad, grasp (%g, %s) %s target %+.4f, allowed "
          "[%+.4f, %+.4f] with its bending joint at %.1f deg" % worst)
    print("FIRMWARE every grasp target inside the fixed soft limits and the side-joint tables:",
          "YES" if all_in else "NO")


if __name__ == "__main__":
    main()
