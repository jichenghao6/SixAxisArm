"""Phase 2.1: Hardware Alignment & Commercial BOM Audit against True 7-Axis Loads."""

from __future__ import annotations

import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
STAGES = ROOT.parent
OUT = ROOT / "output"
OUT.mkdir(parents=True, exist_ok=True)


def main() -> None:
    j345 = json.loads((STAGES / "SixAxisArm-J3J4J5-Drives" / "output" / "j345_selection_and_clearance.json").read_text(encoding="utf-8-sig"))
    j16g = json.loads((STAGES / "SixAxisArm-J1J6Grip-Drives" / "output" / "j16g_selection_and_clearance.json").read_text(encoding="utf-8-sig"))
    j2_val = json.loads((STAGES / "SixAxisArm-J2-DriveSim" / "output" / "j2_drive_validation.json").read_text(encoding="utf-8-sig"))
    gt3_old = json.loads((STAGES / "SixAxisArm-J2-GT3" / "output" / "gt3_load_screen.json").read_text(encoding="utf-8-sig"))
    full_drv = json.loads((STAGES / "SixAxisArm-FullDriveSim" / "drive-parameters.json").read_text(encoding="utf-8-sig"))

    # 1. Single-shaft (-S) vs required dual-shaft (-D) BOM audit
    shaft_audit = {
        "J1": {
            "ListedPart": j16g["CommercialSelection"]["J1"]["MotorGearbox"],
            "RearMountedHardware": "14-bit magnetic/optical encoder",
            "ListedCodeIsSingleShaft": True,
            "RequiredReplacement": "14HS13-0804D-PG19 (custom dual-shaft)",
        },
        "J2": {
            "ListedPart": "17E1KBK05-07 + MGL17-G5 / MGL17-G10",
            "RearMountedHardware": "Integrated closed-loop encoder + 24 V brake",
            "ListedCodeIsSingleShaft": False,
            "Status": "Native closed-loop rear brake + encoder package",
        },
        "J3": {
            "ListedPart": j345["CommercialSelection"]["J3"]["MotorGearbox"],
            "RearMountedHardware": "SWB-004 brake + 14-bit encoder",
            "ListedCodeIsSingleShaft": True,
            "RequiredReplacement": "14HS20-1504D-PG14 + SWB-002 (see brake overload audit)",
        },
        "J4": {
            "ListedPart": j345["CommercialSelection"]["J4"]["MotorGearbox"],
            "RearMountedHardware": "SWB-003 brake + 14-bit encoder",
            "ListedCodeIsSingleShaft": True,
            "RequiredReplacement": "11HS12-0674D-PG5 (dual-shaft)",
        },
        "J5": {
            "ListedPart": j345["CommercialSelection"]["J5"]["MotorGearbox"],
            "RearMountedHardware": "SWB-003 brake + 14-bit encoder",
            "ListedCodeIsSingleShaft": True,
            "RequiredReplacement": "11HS12-0674D-PG27 (dual-shaft)",
        },
        "J6": {
            "ListedPart": j16g["CommercialSelection"]["J6"]["Motor"],
            "RearMountedHardware": "14-bit encoder",
            "ListedCodeIsSingleShaft": True,
            "RequiredReplacement": "8HS15-0604D (dual-shaft)",
        },
        "Gripper": {
            "ListedPart": j16g["CommercialSelection"]["Gripper"]["Motor"],
            "RearMountedHardware": "10-bit encoder",
            "ListedCodeIsSingleShaft": True,
            "RequiredReplacement": "11HS12-0674D (dual-shaft)",
        },
    }

    # 2. J3 SWB-004 brake vs PG14 gearbox limits
    j3_sel = j345["CommercialSelection"]["J3"]
    b_hold = float(j3_sel["BrakeHoldingNm"])
    ratio_j3 = float(j3_sel["Ratio"])
    eta_j3 = float(j3_sel["Efficiency"])
    rated_pg14 = float(j3_sel["GearboxMaxPermissibleNm"])
    peak_pg14 = float(j3_sel["GearboxMomentPermissibleNm"])
    fwd_brake_nm = b_hold * ratio_j3 * eta_j3
    back_brake_nm = b_hold * ratio_j3 / eta_j3
    swb002_hold = 0.16
    j3_brake_audit = {
        "Gearbox": "PG14 (13.73:1)",
        "GearboxMaxPermissibleNm": rated_pg14,
        "GearboxMomentPermissibleNm": peak_pg14,
        "CurrentBrake": "SWB-004 (0.32 Nm)",
        "ForwardOutputBrakeNm": round(fwd_brake_nm, 3),
        "BackdrivenOutputBrakeNm": round(back_brake_nm, 3),
        "OverloadDetected": (fwd_brake_nm > rated_pg14) or (back_brake_nm > peak_pg14),
        "RecommendedBrake": "SWB-002 (0.16 Nm)",
        "RecommendedForwardNm": round(swb002_hold * ratio_j3 * eta_j3, 3),
        "RecommendedBackdrivenNm": round(swb002_hold * ratio_j3 / eta_j3, 3),
        "RecommendedCompliantWithPG14": (swb002_hold * ratio_j3 / eta_j3) < rated_pg14,
    }

    # 3. GT3 Belt + NSK 688ADD bearing re-verification under true 7-axis J2 peak (4.032 Nm)
    gt3_belt_rating_nm = float(j2_val["GT3Scenario"]["ModeledPulleyCeilingNm"])
    true_j2_peak_nm = float(j2_val["GT3Scenario"]["J2PeakAxisTorqueNm"])
    old_j2_peak_nm = float(gt3_old["DesignJointTorqueNm"]) / 2.0
    belt_eff = 0.95
    belt_ratio = 4.0
    nom_pinion_nm = true_j2_peak_nm / (belt_ratio * belt_eff)
    design_2x_joint_nm = 2.0 * true_j2_peak_nm
    design_2x_pinion_nm = 2.0 * nom_pinion_nm
    r_driven = float(gt3_old["DrivenPitchRadiusMm"]) / 1000.0
    span_m = float(gt3_old["BearingCenterSpanMm"]) / 1000.0
    cant_m = float(gt3_old["PulleyCantileverMm"]) / 1000.0
    c0_688 = float(gt3_old["NSK688ADDStaticRadialRatingN"])
    preload_n = 110.0  # Nominal per-span preload from gt3_load_screen.json
    dT_2x = design_2x_joint_nm / r_driven
    f_tight_2x = preload_n + 0.5 * dT_2x
    f_slack_2x = preload_n - 0.5 * dT_2x
    f_pulley_2x = math.hypot(f_tight_2x + f_slack_2x, dT_2x)
    # Cantilever beam reactions with span=19 mm, overhang=12.55 mm
    r_near_2x = f_pulley_2x * (span_m + cant_m) / span_m
    r_far_2x = f_pulley_2x * cant_m / span_m
    m_bend = f_pulley_2x * cant_m
    d_shaft = 0.008
    sigma_b = 32.0 * m_bend / (math.pi * d_shaft**3)
    tau_s = 16.0 * design_2x_joint_nm / (math.pi * d_shaft**3)
    vm_mpa = math.sqrt(sigma_b**2 + 3.0 * tau_s**2) / 1e6

    gt3_recheck = {
        "OldAssumedJ2PeakNm": round(old_j2_peak_nm, 4),
        "True7AxisJ2PeakNm": round(true_j2_peak_nm, 4),
        "PeakIncreasePct": round(100.0 * (true_j2_peak_nm - old_j2_peak_nm) / old_j2_peak_nm, 1),
        "NominalPinionTorqueNm": round(nom_pinion_nm, 4),
        "Design2xJointTorqueNm": round(design_2x_joint_nm, 4),
        "Design2xPinionTorqueNm": round(design_2x_pinion_nm, 4),
        "Conservative9mmGT3PinionRatingNm": round(gt3_belt_rating_nm, 4),
        "Belt2xFactorExceedsConservativeRating": design_2x_pinion_nm > gt3_belt_rating_nm,
        "NominalPinionWithinRating": nom_pinion_nm <= gt3_belt_rating_nm,
        "At110NPreload_2xLoad": {
            "MinimumSlackSpanN": round(f_slack_2x, 2),
            "SlackSpanDropsNegative": f_slack_2x < 0.0,
            "PulleyRadialLoadN": round(f_pulley_2x, 2),
            "NearBearingRadialN": round(r_near_2x, 2),
            "NSK688ADDStaticRatingRatio": round(c0_688 / r_near_2x, 2),
            "Shaft8mmVonMisesMPa": round(vm_mpa, 2),
        },
        "TrackB_MGL17G10_Check": {
            "GearboxRatedContinuousNm": 5.0,
            "GearboxMomentMaxNm": 9.0,
            "PinionPeak1xNm": round(nom_pinion_nm, 4),
            "Pinion2xNm": round(design_2x_pinion_nm, 4),
            "PassesWithWideMargin": design_2x_pinion_nm < 5.0,
        },
    }

    # 4. Motor-limited URDF efforts vs gearbox ceilings
    axes_fd = {int(a["JointIndex"]): a for a in full_drv["Axes"]}
    motor_efforts = {}
    for j in (1, 3, 4, 5, 6):
        ax = axes_fd[j]
        m_out = float(ax["PeakMotorTorqueNm"]) * float(ax["Ratio"]) * float(ax["Efficiency"])
        motor_efforts[f"J{j}"] = {
            "GearboxOutputLimitNm": float(ax["OutputLimitNm"]),
            "MotorLimitedOutputNm": round(m_out, 4),
            "EffectiveUrdfEffortNm": round(min(float(ax["OutputLimitNm"]), m_out), 4),
            "InflationRatioIfUsingGearboxLimit": round(float(ax["OutputLimitNm"]) / m_out, 2),
        }

    # 5. DFM & Tribology register
    dfm_risks = {
        "GripperLeadScrew": {
            "Current": "Custom Ti-6Al-4V Tr8x2 L/R opposed + C36000 leaded brass nut (dry)",
            "CriticalSelfLockMu": 0.0878,
            "Risk": "High custom CNC cost; dry Ti-6Al-4V galling hazard; C36000 labeled bronze in scripts is leaded brass (low mu~0.10 margin 1.14x)",
            "Mitigation": "Use rolled C304 stainless Tr8x1.5 L/R (lambda=3.79 deg, mu_crit=0.0641) with C86300 manganese bronze nuts",
        },
        "J6SpurGearTrain": {
            "Current": j16g["CommercialSelection"]["J6"]["GearTrain"],
            "Risk": "m=0.55 mm is non-standard in ISO 54 / JIS B 1701, requiring custom hobbing",
            "Mitigation": "Migrate to standard ISO 54 module m=0.50 mm (e.g. 16T->48T x 16T->43T = 8.0625:1) or m=0.60 mm",
        },
    }

    report = {
        "CommercialShaftAudit": shaft_audit,
        "J3BrakeOverloadAudit": j3_brake_audit,
        "GT3BeltAndBearingReCheck": gt3_recheck,
        "MotorLimitedJointEfforts": motor_efforts,
        "DFMAndTribologyRisks": dfm_risks,
    }
    out_path = OUT / "hardware_alignment_audit.json"
    out_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"[HardwareAudit] Wrote {out_path}")
    print(json.dumps(report, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
