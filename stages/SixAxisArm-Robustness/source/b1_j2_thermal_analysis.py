"""Milestone B1: Decompose J2 RMS torque, quantify motor-mass sensitivity, and map 2D (r, z) thermal envelope."""

import csv
import json
import math
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parents[1]
J2_STAGE = ROOT.parent / "SixAxisArm-J2-DriveSim"
FULL_STAGE = ROOT.parent / "SixAxisArm-FullDriveSim"
SYS_STAGE = ROOT.parent / "SixAxisArm-SystemSim"
OUT = ROOT / "output"
OUT.mkdir(parents=True, exist_ok=True)


def rot_axis(axis: int, ang: float) -> np.ndarray:
    c, s = math.cos(ang), math.sin(ang)
    if axis == 0:
        return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
    if axis == 1:
        return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def load_kinematics_and_masses():
    arm_layout = json.loads((REPO / "arm-layout.json").read_text(encoding="utf-8-sig"))
    masses = json.loads((J2_STAGE / "detail" / "rigid-group-mass.json").read_text(encoding="utf-8-sig"))
    mass_map = {m["Name"]: m for m in masses}
    origins = {l["Name"]: np.asarray(l["Origin"], dtype=float) for l in arm_layout["Links"]}
    limits = [tuple(j["LimitsDeg"]) for j in arm_layout["Joints"]]
    chain = [
        ("Turret", "Base", 2),
        ("UpperArm", "Turret", 1),
        ("Forearm", "UpperArm", 1),
        ("WristRoll", "Forearm", 0),
        ("WristPitch", "WristRoll", 1),
        ("ToolCarrier", "WristPitch", 0),
    ]
    rel_p = {c: origins[c] - origins[p] for c, p, _ in chain}
    fingers = [np.asarray(f, dtype=float) for f in arm_layout["Fingers"]]
    return origins, limits, chain, rel_p, mass_map, fingers


def fk_all(q, chain, rel_p):
    T = {"Base": (np.eye(3), np.zeros(3))}
    for idx, (child, parent, axis) in enumerate(chain):
        Rp, pp = T[parent]
        R = Rp @ rot_axis(axis, float(q[idx]))
        p = pp + Rp @ rel_p[child]
        T[child] = (R, p)
    return T


def j2_static_gravity_torque(q, payload_kg, chain, rel_p, mass_map, fingers, g=9.81):
    """Exact static gravitational torque required at J2 joint axis (+Y in Turret frame)."""
    T = fk_all(q, chain, rel_p)
    R2, p2 = T["UpperArm"]
    axis2 = R2[:, 1]  # J2 rotates about Turret/UpperArm local Y
    tau = 0.0
    # Links distal to J2: UpperArm, Forearm, WristRoll, WristPitch, ToolCarrier
    for link_name in ("UpperArm", "Forearm", "WristRoll", "WristPitch", "ToolCarrier"):
        R, p = T[link_name]
        com_w = p + R @ np.asarray(mass_map[link_name]["CenterM"], dtype=float)
        m = float(mass_map[link_name]["MassKg"])
        force = np.array([0.0, 0.0, -m * g])
        # Joint must resist gravitational moment: tau_joint = -(axis · (r × F_g))
        tau -= float(np.dot(axis2, np.cross(com_w - p2, force)))
    # JawLeft & JawRight mounted on ToolCarrier
    Rtc, ptc = T["ToolCarrier"]
    for idx, jname in enumerate(("JawLeft", "JawRight")):
        jaw_origin = ptc + Rtc @ fingers[idx]
        # FingerPrismatic rotates +90 or -90 deg about Z in CAD mount (symmetric about pad plane)
        sgn = 1.0 if fingers[idx][1] >= 0 else -1.0
        Rj = Rtc @ rot_axis(2, sgn * math.pi / 2.0)
        com_w = jaw_origin + Rj @ np.asarray(mass_map[jname]["CenterM"], dtype=float)
        m = float(mass_map[jname]["MassKg"])
        force = np.array([0.0, 0.0, -m * g])
        tau -= float(np.dot(axis2, np.cross(com_w - p2, force)))
    if payload_kg > 0.0:
        # Payload centered at tool0 TCP (x_local = +0.059 m = Fingers(0.035) + Finger_pad.Center(0.024))
        pad_w = ptc + Rtc @ np.array([0.059, 0.0, 0.0])
        tau -= float(np.dot(axis2, np.cross(pad_w - p2, np.array([0.0, 0.0, -payload_kg * g]))))
    return tau


def solve_topdown_ik(r, z, rel_p, limits):
    """Exact analytical IK for top-down tool attitude R_tool=[0 0 1; 0 1 0; -1 0 0] in r-z plane (q1=0)."""
    # Geometry in X-Z plane when q1=q4=q6=0:
    # Base->UpperArm Z = 0.125, UpperArm->Forearm Z = +0.170 (L1 = 0.170)
    # Forearm->WristRoll X = +0.155, WristRoll->WristPitch X = +0.033 => L2 = 0.188
    # WristPitch->ToolCarrier X = +0.044, ToolCarrier->tool0 X = +0.059 => tool_ext = 0.103
    z_shoulder = 0.125
    l1 = 0.170
    l2 = 0.188
    tool_ext = 0.103
    # Lateral Y offset between Shoulder (Y=0.025) and ToolCarrier (Y=0.092) cancels in radial plane r = X_pad
    # Top-down requires q2 + q3 + q5 = pi/2 so WristPitch +X points straight down (-Z world)
    xw = r
    zw = z + tool_ext - z_shoulder
    d2 = xw * xw + zw * zw
    cos_q3 = (d2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    # Elbow-up convention matching plan_pick_place.m:
    # UpperArm +Z rotates forward by +q2 (about Y: +Z->+X = +q2); Forearm +X extends along q2+q3-pi/2?
    # Check at q2=0,q3=0: Forearm aligns with UpperArm? At q=0: WristPitch world=[0.188,0.082,0.295]
    # Note at q=0, UpperArm points +Z (l1=0.170), Forearm points +X (l2=0.188)! So built-in 90 deg bend!
    if abs(cos_q3) > 1.0:
        return None
    # With built-in 90 deg bend at J3=0: vector = l1*R_y(q2)*[0;0;1] + l2*R_y(q2+q3)*[1;0;0]
    # Exact length^2 = l1^2 + l2^2 + 2*l1*l2*(-sin(q3))! Because dot([0,0,1], R_y(q3)[1,0,0]) = -sin(q3)!
    sin_q3 = (l1 * l1 + l2 * l2 - d2) / (2.0 * l1 * l2)
    if abs(sin_q3) > 1.0:
        return None
    # Pick elbow-up branch (cos_q3 > 0) matching pick/place q3 ~ 0..60 deg
    for sign in (1.0, -1.0):
        c3 = sign * math.sqrt(max(0.0, 1.0 - sin_q3 * sin_q3))
        q3 = math.atan2(sin_q3, c3)
        # Solve [l1*sin(q2)+l2*cos(q2+q3), l1*cos(q2)-l2*sin(q2+q3)] = [xw, zw]
        # Let A = l1 + l2*sin(q3)? No: l1*sin(q2) + l2*(cos(q2)*c3 - sin(q2)*s3) = xw
        # = (l1 - l2*s3)*sin(q2) + (l2*c3)*cos(q2) = xw
        # And (l1 - l2*s3)*cos(q2) - (l2*c3)*sin(q2) = zw
        a_coef = l1 - l2 * sin_q3
        b_coef = l2 * c3
        q2 = math.atan2(a_coef * xw - b_coef * zw, a_coef * zw + b_coef * xw)
        q5 = (math.pi / 2.0) - q2 - q3
        degs = [0.0, math.degrees(q2), math.degrees(q3), 0.0, math.degrees(q5), 0.0]
        if all(limits[i][0] <= degs[i] <= limits[i][1] for i in (1, 2, 4)):
            # Verify FK pad position accuracy
            q_vec = [0.0, q2, q3, 0.0, q5, 0.0]
            T = fk_all(q_vec, [
                ("Turret", "Base", 2), ("UpperArm", "Turret", 1), ("Forearm", "UpperArm", 1),
                ("WristRoll", "Forearm", 0), ("WristPitch", "WristRoll", 1), ("ToolCarrier", "WristPitch", 0)
            ], rel_p)
            Rtc, ptc = T["ToolCarrier"]
            pad_w = ptc + Rtc @ np.array([0.059, 0.0, 0.0])
            if abs(pad_w[0] - r) < 1e-4 and abs(pad_w[2] - z) < 1e-4:
                return q_vec
    return None


def main():
    origins, limits, chain, rel_p, mass_map, fingers = load_kinematics_and_masses()
    p_j2 = json.loads((J2_STAGE / "output" / "drive_parameters.json").read_text(encoding="utf-8-sig"))
    eta_total = float(p_j2["GearEfficiency"]) * float(p_j2["BeltEfficiency"])  # 0.90 * 0.95 = 0.855

    # 1. Cross-check analytical J2 gravity model against j2_drive_replay.csv
    replay = list(csv.DictReader((J2_STAGE / "output" / "j2_drive_replay.csv").open(encoding="utf-8-sig")))
    full_rows = list(csv.DictReader((FULL_STAGE / "output" / "full_drive_trace.csv").open(encoding="utf-8-sig")))
    sys_rows = list(csv.DictReader((SYS_STAGE / "output" / "system_trace.csv").open(encoding="utf-8-sig")))

    t_r = np.array([float(r["Time_s"]) for r in replay])
    tm_r = np.array([float(r["GT3Motor_Nm"]) for r in replay])
    ta_r = np.array([float(r["GT3AxisTorque_Nm"]) for r in replay])
    rpm_r = np.array([float(r["GT3MotorSpeed_rpm"]) for r in replay])

    t_f = np.array([float(r["Time_s"]) for r in full_rows])
    q_f = np.deg2rad([[float(r[f"J{j}_Actual_deg"]) for j in range(1, 7)] for r in full_rows])
    cube_z_f = np.array([float(r["CubeZ_mm"]) for r in full_rows])
    carry_f = (cube_z_f > 20.5)
    tau_g_series = np.array([
        j2_static_gravity_torque(q_f[i], 0.120 if carry_f[i] else 0.0, chain, rel_p, mass_map, fingers)
        for i in range(len(t_f))
    ])
    # Compare at low acceleration points
    dq2 = np.gradient(q_f[:, 1], t_f)
    ddq2 = np.gradient(dq2, t_f)
    qs_mask = (np.abs(dq2) < 0.05) & (np.abs(ddq2) < 0.05) & (t_f > 0.2)
    tau_a_f = np.array([float(r["J2_Joint_Nm"]) for r in full_rows])
    qs_abs_diff_rms = float(np.sqrt(np.mean((np.abs(tau_a_f[qs_mask]) - np.abs(tau_g_series[qs_mask])) ** 2)))

    # Decomposition on J2_drive_replay
    tau_g_on_r = np.interp(t_r, t_f, tau_g_series)
    grav_axis_rms = float(np.sqrt(np.mean(tau_g_on_r ** 2)))
    actual_axis_rms = float(np.sqrt(np.mean(ta_r ** 2)))
    grav_equiv_motor_20 = tau_g_on_r / (20.0 * eta_total)
    grav_rms_20 = float(np.sqrt(np.mean(grav_equiv_motor_20 ** 2)))
    actual_rms_20 = float(np.sqrt(np.mean(tm_r ** 2)))
    kt_j2, r_j2 = 0.30, 1.6  # A per Nm^-1 and Ohm in Stage 3 electrical-parameters.json
    i2r_baseline_w = float(np.mean((tm_r / kt_j2) ** 2) * r_j2)

    # Phase breakdown across 8.90s cycle
    phases = [
        ("01_Approach_Pick", 0.0, 1.50),
        ("02_Grip_Dwell", 1.50, 2.65),
        ("03_Lift_With_Cube", 2.65, 3.85),
        ("04_Transfer_Loaded", 3.85, 5.35),
        ("05_Lower_To_Place", 5.35, 6.80),
        ("06_Release_Dwell", 6.80, 7.78),
        ("07_Retract_PostPlace", 7.78, 8.90),
    ]
    phase_stats = []
    for pname, t0, t1 in phases:
        m = (t_r >= t0) & (t_r <= t1)
        rms_m = float(np.sqrt(np.mean(tm_r[m] ** 2)))
        rms_g = float(np.sqrt(np.mean(grav_equiv_motor_20[m] ** 2)))
        rms_ax = float(np.sqrt(np.mean(ta_r[m] ** 2)))
        phase_stats.append({
            "Phase": pname, "DurationS": round(t1 - t0, 2),
            "AxisTorqueRmsNm": round(rms_ax, 4),
            "MotorRmsNm": round(rms_m, 4),
            "GravityMotorRmsNm": round(rms_g, 4),
            "CopperLossW": round(float(np.mean((tm_r[m] / kt_j2) ** 2) * r_j2), 3),
        })

    # SystemSim Nominal full cycle (Home -> Pick -> Place -> Home) J2 RMS
    nom_sys = [r for r in sys_rows if r["Scenario"] == "Nominal"]
    sys_t = np.array([float(r["Time_s"]) for r in nom_sys])
    sys_m2 = np.array([float(r["MotorNm2"]) for r in nom_sys])
    sys_rms_full = float(np.sqrt(np.mean(sys_m2 ** 2)))

    # 2. Motor mass discrepancy (0.76 kg English vs 0.50 kg French) sensitivity on Turret & J1 (parallel-axis corrected)
    turret_m = float(mass_map["Turret"]["MassKg"])
    turret_com = np.asarray(mass_map["Turret"]["CenterM"], dtype=float)
    turret_I = np.asarray(mass_map["Turret"]["InertiaKgM2"]).reshape(3, 3)
    turret_Izz_com = float(turret_I[2, 2])
    turret_Izz_j1 = turret_Izz_com + turret_m * float(turret_com[0] ** 2 + turret_com[1] ** 2)
    dm = 0.760 - 0.500  # 0.260 kg
    y_motor = -0.240
    dI_zz = dm * (y_motor ** 2)
    peak_ddq1 = float(np.max(np.abs(np.gradient(np.gradient(
        np.deg2rad([float(r["J1_Actual_deg"]) for r in full_rows]), t_f), t_f))))
    mass_sensitivity = {
        "VendorMassHighKg": 0.760,
        "VendorMassLowKg": 0.500,
        "DeltaMassKg": dm,
        "MotorCenterRadiusM": abs(y_motor),
        "J2StaticAndDynamicImpact": "0% (motor & MGL17 gearbox sit on Turret frame upstream of J2 axis)",
        "TurretDeltaMassKg": -dm,
        "TurretDeltaIzzKgM2": round(-dI_zz, 5),
        "TurretCentroidalIzzKgM2": round(turret_Izz_com, 5),
        "TurretJ1AxisIzzKgM2": round(turret_Izz_j1, 5),
        "TurretCentroidalIzzPctChange": round(-100.0 * dI_zz / turret_Izz_com, 2),
        "TurretIzzPercentChange": round(-100.0 * dI_zz / turret_Izz_j1, 2),
        "PeakJ1AccelRadS2": round(peak_ddq1, 3),
        "PeakJ1AxisTorqueDeltaNm": round(dI_zz * peak_ddq1, 5),
    }

    # 3. 2D (r, z) workspace static J2 thermal envelope sweep
    rs = np.round(np.arange(0.110, 0.365, 0.005), 4)
    zs = np.round(np.arange(0.010, 0.385, 0.005), 4)
    workspace_maps = {}
    summary_env = {}
    for pay_g in (0, 120, 200):
        pay_kg = pay_g / 1000.0
        grid_20 = np.full((len(zs), len(rs)), np.nan)
        grid_40 = np.full((len(zs), len(rs)), np.nan)
        reachable = 0
        safe_180_20 = 0
        safe_200_20 = 0
        safe_180_40 = 0
        max_r_180_20 = 0.0
        max_r_200_20 = 0.0
        max_r_all = 0.0
        for iz, z in enumerate(zs):
            for ir, r in enumerate(rs):
                q_sol = solve_topdown_ik(float(r), float(z), rel_p, limits)
                if q_sol is None:
                    continue
                reachable += 1
                max_r_all = max(max_r_all, float(r))
                tau_g = abs(j2_static_gravity_torque(q_sol, pay_kg, chain, rel_p, mass_map, fingers))
                tm20 = tau_g / (20.0 * eta_total)
                tm40 = tau_g / (40.0 * eta_total)
                grid_20[iz, ir] = round(tm20, 5)
                grid_40[iz, ir] = round(tm40, 5)
                if tm20 <= 0.180:
                    safe_180_20 += 1
                    max_r_180_20 = max(max_r_180_20, float(r))
                if tm20 <= 0.200:
                    safe_200_20 += 1
                    max_r_200_20 = max(max_r_200_20, float(r))
                if tm40 <= 0.180:
                    safe_180_40 += 1
        workspace_maps[str(pay_g)] = {
            "Motor20to1_Nm": [[None if np.isnan(v) else float(v) for v in row] for row in grid_20],
            "Motor40to1_Nm": [[None if np.isnan(v) else float(v) for v in row] for row in grid_40],
        }
        summary_env[f"Payload_{pay_g}g"] = {
            "ReachablePoints": reachable,
            "MaxReachMm": round(max_r_all * 1000.0, 1),
            "SafeMargin10Pct_20to1_Ratio": round(safe_180_20 / max(reachable, 1), 4),
            "ContinuousScreen_20to1_Ratio": round(safe_200_20 / max(reachable, 1), 4),
            "SafeMargin10Pct_20to1_MaxReachMm": round(max_r_180_20 * 1000.0, 1),
            "ContinuousScreen_20to1_MaxReachMm": round(max_r_200_20 * 1000.0, 1),
            "SafeMargin10Pct_40to1_Ratio": round(safe_180_40 / max(reachable, 1), 4),
        }

    # 4. Brake-assisted standby & spring-balancer analytical comparisons
    standby_options = {
        f"BrakeStandby_{pct}pct": round(actual_rms_20 * math.sqrt(1.0 - pct / 100.0), 4)
        for pct in (10, 15, 20, 30)
    }
    spring_1p2nm_rms_20 = float(np.sqrt(np.mean((np.maximum(0.0, np.abs(ta_r) - 1.20) / (20.0 * eta_total)) ** 2)))

    # 5. Lumped Thermal Model: real copper temp rise + continuous brake coil + chopper standby current
    b1_sim = json.loads((OUT / "b1_j2_thermal_sim.json").read_text(encoding="utf-8-sig"))
    rms_track_a = float(b1_sim["ShapedCycle_20to1"]["MotorRmsTorqueNm"])
    rms_track_b = float(b1_sim["GearboxUpgrade_MGL17G10_40to1"]["MotorRmsTorqueNm"])
    r25_ohm = 1.75  # 17E1KBK05-07 nominal phase resistance at 25 C (vs 1.60 sim)
    alpha_cu = 0.00393
    r_th = 5.5      # C/W natural convection + turret mounting estimate for NEMA 17 closed-loop + brake stack
    t_amb = 25.0
    p_brake_sys = 5.5
    p_brake_ds = 3.9

    def solve_steady_temp(tau_rms: float, p_brake_w: float, i_idle_min_a: float = 0.0):
        # Solve self-consistent T = T_amb + R_th * (P_cu(T) + P_brake) iteratively
        i_rms = max(i_idle_min_a, tau_rms / kt_j2)
        temp_c = t_amb + r_th * (i_rms**2 * r25_ohm + p_brake_w)
        for _ in range(15):
            r_t = r25_ohm * (1.0 + alpha_cu * (temp_c - 25.0))
            p_cu = i_rms**2 * r_t
            temp_c = t_amb + r_th * (p_cu + p_brake_w)
        r_t = r25_ohm * (1.0 + alpha_cu * (temp_c - 25.0))
        p_cu = i_rms**2 * r_t
        return {
            "IrmsA": round(i_rms, 3),
            "HotWindingOhm": round(r_t, 3),
            "CopperLossW": round(p_cu, 3),
            "BrakeCoilW": round(p_brake_w, 2),
            "TotalHeatW": round(p_cu + p_brake_w, 3),
            "DeltaTC": round(temp_c - t_amb, 1),
            "SteadyTempC": round(temp_c, 1),
        }

    base_hot = solve_steady_temp(actual_rms_20, p_brake_sys, 0.0)
    ta_hot = solve_steady_temp(rms_track_a, p_brake_sys, 0.0)
    tb_hot = solve_steady_temp(rms_track_b, p_brake_sys, 0.0)
    tb_ds_brake = solve_steady_temp(rms_track_b, p_brake_ds, 0.0)
    tb_chopper_0p5a = solve_steady_temp(rms_track_b, p_brake_sys, 0.50)

    lumped_thermal = {
        "Assumptions": {
            "ColdPhaseResistanceOhm_25C": r25_ohm,
            "SimBaselineResistanceOhm": r_j2,
            "ThermalResistanceCPerW": r_th,
            "AmbientTempC": t_amb,
            "BrakeCoilPowerSysW": p_brake_sys,
            "BrakeCoilPowerDatasheetW": p_brake_ds,
        },
        "Baseline_20to1_FOC": base_hot,
        "TrackA_20to1_Folded_FOC": ta_hot,
        "TrackB_40to1_FOC_5p5WBrake": tb_hot,
        "TrackB_40to1_FOC_3p9WBrake": tb_ds_brake,
        "TrackB_40to1_Chopper0p50A_5p5WBrake": tb_chopper_0p5a,
        "CopperOnlyReductionTrackBvsBasePct": round(100.0 * (base_hot["CopperLossW"] - tb_hot["CopperLossW"]) / base_hot["CopperLossW"], 1),
        "TotalHeatReductionWithBrakeTrackBvsBasePct": round(100.0 * (base_hot["TotalHeatW"] - tb_hot["TotalHeatW"]) / base_hot["TotalHeatW"], 1),
    }

    # 6. Distal J4/J5 gearbox mass & wiring harness sensitivity check (+150 g motors/PG + 140 g harness)
    import copy
    mass_adj = copy.deepcopy(mass_map)
    # J4 PG5 (+0.080 kg on WristRoll) & J5 PG27 (+0.070 kg on WristPitch) + harness along arm
    mass_adj["UpperArm"]["MassKg"] += 0.060
    mass_adj["Forearm"]["MassKg"] += 0.050
    mass_adj["WristRoll"]["MassKg"] += 0.080 + 0.030
    mass_adj["WristPitch"]["MassKg"] += 0.070
    tau_g_adj = np.array([
        j2_static_gravity_torque(q_f[i], 0.120 if carry_f[i] else 0.0, chain, rel_p, mass_adj, fingers)
        for i in range(len(t_f))
    ])
    delta_grav_rms_axis = float(np.sqrt(np.mean(tau_g_adj ** 2))) - grav_axis_rms
    # Add first-order gravity delta to baseline J2 motor RMS for Track A & Track B screening
    proj_20_rms = actual_rms_20 + delta_grav_rms_axis / (20.0 * eta_total)
    proj_20_shaped_rms = rms_track_a + delta_grav_rms_axis / (20.0 * eta_total)
    proj_40_rms = rms_track_b + delta_grav_rms_axis / (40.0 * eta_total)
    peak_axis_j2 = float(b1_sim["GearboxUpgrade_MGL17G10_40to1"]["J2PeakAxisTorqueNm"])
    # Check MGL17-G10 output torque (axis / (BeltRatio=4 * BeltEff=0.95)) vs 5.0 Nm continuous / 9.0 Nm max
    mgl17_peak_out_nm = peak_axis_j2 / (4.0 * 0.95)
    mgl17_rms_out_nm = actual_axis_rms / (4.0 * 0.95)

    distal_sensitivity = {
        "AddedDistalGearboxMassKg": {"WristRoll_J4PG5": 0.080, "WristPitch_J5PG27": 0.070},
        "AddedHarnessMassKg": {"UpperArm": 0.060, "Forearm": 0.050, "WristRoll": 0.030, "TotalAddedKg": 0.290},
        "DeltaJ2GravityRmsAxisNm": round(delta_grav_rms_axis, 4),
        "Projected20to1_BaselineMotorRmsNm": round(proj_20_rms, 4),
        "Projected20to1_ShapedMotorRmsNm": round(proj_20_shaped_rms, 4),
        "Projected40to1_MGL17G10_MotorRmsNm": round(proj_40_rms, 4),
        "TrackA_20to1_BaselineExceeds0p200NmScreen": proj_20_rms > 0.200,
        "MGL17G10_ContinuousOutputNm": 5.0,
        "MGL17G10_MaxPermissibleOutputNm": 9.0,
        "MGL17G10_ActualRmsOutputNm": round(mgl17_rms_out_nm, 3),
        "MGL17G10_ActualPeakOutputNm": round(mgl17_peak_out_nm, 3),
        "MGL17G10_WithinTorqueRatings": mgl17_rms_out_nm <= 5.0 and mgl17_peak_out_nm <= 9.0,
    }

    report = {
        "QuasiStaticCrossCheckRmsNm": round(qs_abs_diff_rms, 5),
        "BaselineCycle8p90s": {
            "MotorRmsNm": round(actual_rms_20, 4),
            "AxisTorqueRmsNm": round(actual_axis_rms, 4),
            "ThermalMarginPct": round(100.0 * (0.200 - actual_rms_20) / 0.200, 2),
            "GravityOnlyAxisRmsNm": round(grav_axis_rms, 4),
            "GravityOnlyMotorRmsNm": round(grav_rms_20, 4),
            "GravityShareOfAxisRmsPct": round(100.0 * grav_axis_rms / actual_axis_rms, 1),
            "GravityShareOfRmsPct": round(100.0 * min(grav_axis_rms / actual_axis_rms, 1.0), 1),
            "MeanCopperLossW": round(i2r_baseline_w, 3),
            "PhaseBreakdown": phase_stats,
        },
        "SystemSimFullCycle10p49s": {
            "DurationS": round(float(sys_t[-1]), 2),
            "MotorRmsNm": round(sys_rms_full, 4),
            "ThermalMarginPct": round(100.0 * (0.200 - sys_rms_full) / 0.200, 2),
        },
        "VendorMotorMassSensitivity": mass_sensitivity,
        "LumpedThermalModel": lumped_thermal,
        "DistalMassAndHarnessSensitivity": distal_sensitivity,
        "WorkspaceGrid": {"R_m": rs.tolist(), "Z_m": zs.tolist()},
        "WorkspaceSummary": summary_env,
        "WorkspaceMaps": workspace_maps,
        "AnalyticalMitigationOptions": {
            "BrakeStandbyRmsNm": standby_options,
            "PassiveSpring1p2Nm_RmsNm": round(spring_1p2nm_rms_20, 4),
        },
    }
    (OUT / "b1_workspace_and_decomposition.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    compact = {k: v for k, v in report.items() if k != "WorkspaceMaps"}
    print(json.dumps(compact, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
