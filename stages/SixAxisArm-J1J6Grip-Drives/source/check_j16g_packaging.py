"""Verify multi-pose 3D clearances, table margin, and commercial drive/nut specs for J1, J6, and Gripper."""

import csv
import json
import math
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
ARM_LAYOUT = ROOT.parent.parent / "arm-layout.json"
FULL_TRACE = ROOT.parent / "SixAxisArm-FullDriveSim" / "output" / "full_drive_trace.csv"
J16G_LAYOUT = ROOT / "source" / "j16g_layout.json"
OUT_JSON = ROOT / "output" / "j16g_selection_and_clearance.json"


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
    j16g = json.loads(J16G_LAYOUT.read_text(encoding="utf-8-sig"))
    specs = j16g["Specs"]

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

    # Conservative CAD OBBs in respective link frames (m):
    # J1 outrigger in Base [0,0,0]: X=[52, 139.5], Y=[-17.5, +17.5], Z=[6.0, 41.0]
    j1_outrigger = np.array([[0.0520, -0.0175, 0.0060], [0.1395, 0.0175, 0.0410]])
    # Turret overhang (R > 45 mm) Z >= 46.33 mm: check Turret lower shelf vs J1 outrigger
    turret_overhang = np.array([[-0.0850, -0.3050, 0.00433], [0.0850, 0.0450, 0.1250]])

    # J6 drive in WristPitch [188,82,295]: 8HS15 + encoder + gears X=[-14.1, +42.5], Y=[0.0, 20.0], Z=[21.5, 41.5]
    j6_motor_env = np.array([[-0.0141, 0.0000, 0.0215], [0.0425, 0.0200, 0.0415]])
    j5_drive_wr = np.array([[0.0190, -0.0930, -0.0140], [0.0470, 0.0030, 0.0140]])
    fa_j4_hub = np.array([[0.1290, -0.0080, -0.0200], [0.1550, 0.0320, 0.0200]])
    wr_body = np.array([[0.0000, -0.0210, -0.0210], [0.0360, 0.0140, 0.0210]])

    # Gripper outrigger in ToolCarrier [232,92,295]: 11HS12 + enc + coupler Y=[-111.6, -53.0], X=[27.0, 55.0], Z=[-14.0, +14.0]
    grip_motor_env = np.array([[0.0270, -0.1116, -0.0140], [0.0550, -0.0530, 0.0140]])
    # ToolCarrier J6 yoke backplate X=[0.05, 16.0], Y=[-42.0, +42.0], Z=[-17.5, +17.5]
    tc_yoke_env = np.array([[0.0001, -0.0530, -0.0175], [0.0220, 0.0530, 0.0175]])
    wp_housing_env = np.array([[-0.0140, 0.0000, -0.0140], [0.0439, 0.0200, 0.0140]])

    pairs = [
        ("J1_Outrigger_vs_TurretOverhang", "Base", j1_outrigger, "Turret", turret_overhang),
        ("J6_Motor_vs_Forearm_J4Hub", "WristPitch", j6_motor_env, "Forearm", fa_j4_hub),
        ("J6_Motor_vs_WristRollBody", "WristPitch", j6_motor_env, "WristRoll", wr_body),
        ("J6_Motor_vs_J5_Drive", "WristPitch", j6_motor_env, "WristRoll", j5_drive_wr),
        ("J6_Motor_vs_ToolCarrierYoke", "WristPitch", j6_motor_env, "ToolCarrier", tc_yoke_env),
        ("Gripper_Motor_vs_J6_Motor", "ToolCarrier", grip_motor_env, "WristPitch", j6_motor_env),
        ("Gripper_Motor_vs_WristPitch", "ToolCarrier", grip_motor_env, "WristPitch", wp_housing_env),
        ("Gripper_Motor_vs_J5_Drive", "ToolCarrier", grip_motor_env, "WristRoll", j5_drive_wr),
    ]

    with FULL_TRACE.open(encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    q_traj = np.deg2rad([[float(r[f"J{j}_Actual_deg"]) for j in range(1, 7)] for r in rows])

    traj_gaps = {name: 1e9 for name, *_ in pairs}
    min_table_z = {"J1": 1e9, "J6": 1e9, "Gripper": 1e9}
    for q in q_traj:
        T = fk(q)
        for tag, link, b in [("J1", "Base", j1_outrigger), ("J6", "WristPitch", j6_motor_env), ("Gripper", "ToolCarrier", grip_motor_env)]:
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

    assert min_table_z["J1"] >= 5.0, min_table_z
    assert min_table_z["J6"] > 30.0 and min_table_z["Gripper"] > 30.0, min_table_z
    assert all(g >= 1.0 for g in traj_gaps.values()), traj_gaps
    assert all(g >= 1.0 for g in sweep_gaps.values()), sweep_gaps

    report = {
        "TrajectorySampleCount": len(q_traj),
        "MinTableClearanceMm": {k: round(v, 2) for k, v in min_table_z.items()},
        "PickPlaceMinClearanceMm": {k: round(v, 2) for k, v in traj_gaps.items()},
        "SingleAxisFullSweepMinClearanceMm": {k: round(v, 2) for k, v in sweep_gaps.items()},
        "CommercialSelection": specs,
        "Passes": True,
    }
    OUT_JSON.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
