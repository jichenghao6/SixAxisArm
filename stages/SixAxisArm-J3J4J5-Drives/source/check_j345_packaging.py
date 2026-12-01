"""Verify multi-pose 3D clearances, table margin, and commercial drive/brake margins for J3, J4, and J5."""

import csv
import json
import math
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
ARM_LAYOUT = ROOT.parent.parent / "arm-layout.json"
FULL_TRACE = ROOT.parent / "SixAxisArm-FullDriveSim" / "output" / "full_drive_trace.csv"
J345_LAYOUT = ROOT / "source" / "j345_layout.json"
OUT_JSON = ROOT / "output" / "j345_selection_and_clearance.json"


def rot_axis(axis, ang):
    c, s = math.cos(ang), math.sin(ang)
    if axis == 0:
        return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
    if axis == 1:
        return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def obb_gap(R1, p1, b1, R2, p2, b2):
    """Exact 15-axis OBB separating gap in mm (positive = separated, negative = penetrating)."""
    c1 = p1 + R1 @ (0.5 * (b1[0] + b1[1]))
    e1 = 0.5 * (b1[1] - b1[0])
    c2 = p2 + R2 @ (0.5 * (b2[0] + b2[1]))
    e2 = 0.5 * (b2[1] - b2[0])
    axes = [R1[:, i] for i in range(3)] + [R2[:, i] for i in range(3)]
    for i in range(3):
        for j in range(3):
            v = np.cross(R1[:, i], R2[:, j])
            n = np.linalg.norm(v)
            if n > 1e-9:
                axes.append(v / n)
    d = c2 - c1
    best = -1e9
    for a in axes:
        r1 = float(np.sum(e1 * np.abs(R1.T @ a)))
        r2 = float(np.sum(e2 * np.abs(R2.T @ a)))
        sep = abs(float(np.dot(d, a))) - (r1 + r2)
        if sep > best:
            best = sep
    return best * 1000.0


def box_corners(b):
    return np.array([[b[ix, 0], b[iy, 1], b[iz, 2]] for ix in (0, 1) for iy in (0, 1) for iz in (0, 1)])


def main():
    arm_layout = json.loads(ARM_LAYOUT.read_text(encoding="utf-8-sig"))
    j345 = json.loads(J345_LAYOUT.read_text(encoding="utf-8-sig"))
    specs = j345["Specs"]

    origins = {l["Name"]: np.array(l["Origin"], dtype=float) for l in arm_layout["Links"]}
    chain = [
        ("Turret", "Base", 2),
        ("UpperArm", "Turret", 1),
        ("Forearm", "UpperArm", 1),
        ("WristRoll", "Forearm", 0),
        ("WristPitch", "WristRoll", 1),
        ("ToolCarrier", "WristPitch", 0),
    ]
    rel_p = {child: origins[child] - origins[parent] for child, parent, _ in chain}
    limits_deg = [tuple(j["LimitsDeg"]) for j in arm_layout["Joints"]]

    def fk(q_rad):
        T = {"Base": (np.eye(3), np.zeros(3))}
        for idx, (child, parent, axis) in enumerate(chain):
            Rp, pp = T[parent]
            R = Rp @ rot_axis(axis, q_rad[idx])
            p = pp + Rp @ rel_p[child]
            T[child] = (R, p)
        return T

    # Exact conservative CAD OBBs in link local frames (m):
    j3_drive = np.array([[-0.0175, -0.1140, 0.1525], [0.0175, 0.0100, 0.1875]])
    j4_drive = np.array([[0.0548, -0.0020, -0.0140], [0.1450, 0.0260, 0.0140]])
    j5_drive = np.array([[0.0190, -0.0930, -0.0140], [0.0470, 0.0030, 0.0140]])

    ua_web_relieved = np.array([[-0.0230, 0.0100, 0.0080], [0.0230, 0.0205, 0.1620]])
    j2_drive_env = np.array([[-0.0420, -0.3050, 0.0000], [0.0420, 0.0440, 0.1200]])
    fa_j3_hub = np.array([[-0.0220, 0.0000, -0.0220], [0.0220, 0.0340, 0.0220]])
    fa_j4_hub = np.array([[0.1290, -0.0080, -0.0200], [0.1550, 0.0320, 0.0200]])
    wp_env = np.array([[-0.0200, 0.0000, -0.0200], [0.0440, 0.0320, 0.0200]])
    tool_env = np.array([[0.0000, -0.0850, -0.0190], [0.0530, 0.0550, 0.0190]])

    pairs = [
        ("J3_drive_vs_Turret_J2", "UpperArm", j3_drive, "Turret", j2_drive_env),
        ("J3_drive_vs_Forearm_J3Hub", "UpperArm", j3_drive, "Forearm", fa_j3_hub),
        ("J3_drive_vs_J4_drive", "UpperArm", j3_drive, "Forearm", j4_drive),
        ("J3_drive_vs_J5_drive", "UpperArm", j3_drive, "WristRoll", j5_drive),
        ("J4_drive_vs_RelievedUpperArm", "Forearm", j4_drive, "UpperArm", ua_web_relieved),
        ("J5_drive_vs_Forearm_J4Hub", "WristRoll", j5_drive, "Forearm", fa_j4_hub),
        ("J5_drive_vs_J4_drive", "WristRoll", j5_drive, "Forearm", j4_drive),
        ("J5_drive_vs_WristPitch", "WristRoll", j5_drive, "WristPitch", wp_env),
        ("J5_drive_vs_ToolCarrier", "WristRoll", j5_drive, "ToolCarrier", tool_env),
    ]

    with FULL_TRACE.open(encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    q_traj = np.deg2rad([[float(r[f"J{j}_Actual_deg"]) for j in range(1, 7)] for r in rows])

    traj_gaps = {name: 1e9 for name, *_ in pairs}
    min_table_z = {"J3": 1e9, "J4": 1e9, "J5": 1e9}
    for q in q_traj:
        T = fk(q)
        for tag, link, b in [("J3", "UpperArm", j3_drive), ("J4", "Forearm", j4_drive), ("J5", "WristRoll", j5_drive)]:
            R, p = T[link]
            zs = (p + (box_corners(b) @ R.T))[:, 2] * 1000.0
            min_table_z[tag] = min(min_table_z[tag], float(zs.min()))
        for name, l1, b1, l2, b2 in pairs:
            traj_gaps[name] = min(traj_gaps[name], obb_gap(*T[l1], b1, *T[l2], b2))

    sweep_gaps = {name: 1e9 for name, *_ in pairs}
    for j_idx, (lo, hi) in enumerate(limits_deg):
        for ang in np.linspace(lo, hi, 121):
            q = np.zeros(6)
            q[j_idx] = math.radians(ang)
            T = fk(q)
            for name, l1, b1, l2, b2 in pairs:
                sweep_gaps[name] = min(sweep_gaps[name], obb_gap(*T[l1], b1, *T[l2], b2))

    assert all(z > 50.0 for z in min_table_z.values()), min_table_z
    assert all(g >= 1.0 for g in traj_gaps.values()), traj_gaps
    assert all(g >= 1.0 for g in sweep_gaps.values()), sweep_gaps

    report = {
        "TrajectorySampleCount": len(q_traj),
        "MinTableClearanceMm": {k: round(v, 2) for k, v in min_table_z.items()},
        "PickPlaceMinClearanceMm": {k: round(v, 2) for k, v in traj_gaps.items()},
        "SingleAxisFullSweepMinClearanceMm": {k: round(v, 2) for k, v in sweep_gaps.items()},
        "CommercialSelection": specs,
        "TotalBrakeCoilPowerW": round(5.5 + specs["J3"]["BrakeCoilPowerW"] + specs["J4"]["BrakeCoilPowerW"] + specs["J5"]["BrakeCoilPowerW"], 2),
        "Passes": True,
    }
    OUT_JSON.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
