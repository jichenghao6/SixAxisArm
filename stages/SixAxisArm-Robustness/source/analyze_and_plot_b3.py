"""Milestone B3: Analytical Tr8x2 Self-Lock Analysis, Safety Operating Envelope & Sweep Plots."""

from __future__ import annotations

import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "output"


def analyze_tr8x2_screw() -> dict:
    """Exact DIN 103 Tr8x2 opposed L/R trapezoidal lead-screw self-lock & efficiency sweep."""
    p_mm = 2.0
    d2_mm = 7.0
    beta_rad = math.radians(15.0)  # ISO 2901 / DIN 103 half thread angle (30 deg included)
    lam_rad = math.atan(p_mm / (math.pi * d2_mm))
    lam_deg = math.degrees(lam_rad)
    mu_crit = math.tan(lam_rad) * math.cos(beta_rad)

    t_motor_peak_nm = 0.056  # 11HS12-0674S peak command torque (0.8 * 0.070 N·m)
    lead_opposed_m = 0.004   # L+R combined jaw closing travel per motor revolution

    sweep = []
    for mu in np.round(np.linspace(0.06, 0.16, 21), 4):
        rho_rad = math.atan(float(mu) / math.cos(beta_rad))
        rho_deg = math.degrees(rho_rad)
        eta_fwd = math.tan(lam_rad) / math.tan(lam_rad + rho_rad)
        f_uncapped_n = (2.0 * math.pi * t_motor_peak_nm * eta_fwd) / lead_opposed_m
        f_total_n = min(28.0, f_uncapped_n)
        self_lock = bool(rho_rad > lam_rad)
        sweep.append(
            {
                "MuScrew": float(mu),
                "FrictionAnglePrimeDeg": round(rho_deg, 2),
                "LeadAngleDeg": round(lam_deg, 2),
                "SelfLockMarginRatio": round(rho_rad / lam_rad, 3),
                "SelfLockingGuaranteed": self_lock,
                "ForwardEfficiencyPct": round(eta_fwd * 100.0, 2),
                "UncappedEachJawThrustN": round(0.5 * f_uncapped_n, 2),
                "CappedTotalThrustN": round(f_total_n, 2),
                "MaxTotalThrustN": round(f_total_n, 2),
            }
        )
    return {
        "Spec": "DIN 103 Tr8x2 L/R Opposed (Ti-6Al-4V screw + C36000 leaded brass / bronze nut; warning: dry Ti/brass mu can approach 0.08-0.12)",
        "PitchMm": p_mm,
        "PitchDiameterMm": d2_mm,
        "HalfThreadAngleDeg": 15.0,
        "LeadAngleDeg": round(lam_deg, 3),
        "CriticalSelfLockFriction": round(mu_crit, 4),
        "GreaseFailureBandMu": [0.06, round(mu_crit, 4)],
        "DrySelfLockBandMu": [0.10, 0.16],
        "SweepCurve": sweep,
    }


def synthesize_soe(sweep_data: dict, b1: dict, b2: dict, screw: dict) -> dict:
    """Combine verified B1, B2, and B3 boundaries into a machine-readable Safety Operating Envelope."""
    cases = {c["Name"]: c for c in sweep_data["Cases"]}

    payload_nom_pass = [c["MassG"] for c in sweep_data["Cases"] if c["Group"] == "PayloadNominal" and c["Passed"]]
    fric120_pass = [c["MuStatic"] for c in sweep_data["Cases"] if c["Group"] == "FrictionNom120g" and c["Passed"]]
    fric200_pass = [c["MuStatic"] for c in sweep_data["Cases"] if c["Group"] == "FrictionNom200g" and c["Passed"]]
    volt_pass = [c["BusV"] for c in sweep_data["Cases"] if c["Group"] == "VoltageNominal" and c["Passed"]]

    return {
        "VerifiedAt": sweep_data["Timestamp"],
        "TotalSimscapeSweepCases": sweep_data["TotalCases"],
        "PassedSweepCases": sum(1 for c in sweep_data["Cases"] if c["Passed"]),
        "OperatingEnvelope": {
            "PayloadRangeGrams_SystemSim": {
                "VerifiedPassBandG": [min(payload_nom_pass), max(payload_nom_pass)] if payload_nom_pass else [],
                "LowerLimitReason": f"50 g (0.49 N) trips SupportedTableNormalN = {sweep_data['SupportedTableThresholdN']} N (min >= 67 g)",
                "UpperDesignRatingG": 200,
                "J2RmsAt200g_TaskWindow_Nm": cases["Nom_200g"]["J2MotorTaskRmsNm"],
                "PowerLossHeld220g": bool(cases["PL_220g"]["Passed"]),
            },
            "ThermalContinuousReach_TrackA_20to1_Mm": {
                "Payload_0g": b1["TrackA_ZeroHardware_20to1"]["WorkspaceCoverage_180mNm_10pctMargin"]["Payload_0g"]["MaxContinuousReachMm"],
                "Payload_120g": b1["TrackA_ZeroHardware_20to1"]["WorkspaceCoverage_180mNm_10pctMargin"]["Payload_120g"]["MaxContinuousReachMm"],
                "Payload_200g": b1["TrackA_ZeroHardware_20to1"]["WorkspaceCoverage_180mNm_10pctMargin"]["Payload_200g"]["MaxContinuousReachMm"],
                "RequiresShapedFoldedTransfer": True,
            },
            "ThermalContinuousReach_TrackB_40to1_Mm": {
                "Payload_0_to_200g": 355.0,
                "WorkspaceCoveragePct": 100.0,
                "J2RmsTorqueNm": b1["TrackB_UniversalUpgrade_40to1"]["J2MotorRmsTorqueNm"],
            },
            "FingerPadStaticFrictionMu": {
                "PassMin_120g": min(fric120_pass) if fric120_pass else None,
                "PassMin_200g": min(fric200_pass) if fric200_pass else None,
                "RecommendedDesignMin": 0.35,
            },
            "LeadScrewSelfLockFrictionMu": {
                "CriticalThreshold": screw["CriticalSelfLockFriction"],
                "SafeDryBronzeTiRange": [0.10, 0.16],
                "GreasedFailureSimulation": {
                    "Passed": bool(cases["PL_GreasedScrew"]["Passed"]),
                    "CubeDropMm": cases["PL_GreasedScrew"]["CubeDropAfterOpenMm"],
                },
            },
            "SupplyBusVoltageV": {
                "VerifiedNominalPassRangeV": [min([24.0] + volt_pass), max([24.0] + volt_pass)],
                "MinPassingLowLineV": min([24.0] + volt_pass),
                "LowLineTripCase22p2V": cases["Nom_22p2V"]["StatusNote"],
                "PowerLossHoldUpMs_at_22p8V": cases["PL_22p8V"]["HoldUpMs"],
                "BrakeLeadMs_at_22p8V": cases["PL_22p8V"]["BrakeLeadBeforeDisableMs"],
            },
            "CombinedWorstCaseCorner_200g_Mu0p30_22p8V": {
                "NominalPassed": bool(cases["WC_Nom_200g_030_228"]["Passed"]),
                "NominalFinalXYErrMm": cases["WC_Nom_200g_030_228"]["FinalXYErrorMm"],
                "PowerLossPassed": bool(cases["WC_PL_200g_030_228"]["Passed"]),
                "PowerLossDropMm": cases["WC_PL_200g_030_228"]["CubeDropAfterOpenMm"],
            },
            "StructuralBoundaries_B2": {
                "ToolCarrier_XY_ShockSF": b2["ToolCarrier_J6Yoke"]["Shock_3p5g_200g_28NClamp"]["SafetyFactor_XY_75MPa"],
                "ToolCarrier_Z_ShockSF_Warning": b2["ToolCarrier_J6Yoke"]["Shock_3p5g_200g_28NClamp"]["SafetyFactor_Z_55MPa"],
                "ToolCarrier_CNC6061_ShockSF": b2["ToolCarrier_J6Yoke"]["Cnc6061T6_UpgradeSensitivity"]["ShockSafetyFactor_276MPa"],
                "WristPitch_ShockSF": b2["WristPitch_J6Housing"]["Shock_3p5g_200g_Stall25N"]["SafetyFactor_276MPa"],
                "GT3MotorPlate_ShockSF": b2["GT3_MotorPlate"]["EmergencyBrake_UncoordinatedShock"]["SafetyFactor_276MPa"],
                "Payload120g_TipDroopMm": b2["FullArmComplianceAndFrequency"]["Payload_120g"]["IncrementalPayloadSagMm"],
                "FirstNaturalFrequencyHz_120g": b2["FullArmComplianceAndFrequency"]["Payload_120g"]["FirstNaturalFrequencyHz"],
            },
        },
        "LeadScrewAnalysis": screw,
    }


def plot_sweep_envelope(sweep_data: dict) -> Path:
    """Plot 2x2 parameter sweep results across Payload, Pad Friction, Bus Voltage & PowerLoss Drop."""
    cases = sweep_data["Cases"]
    by_name = {c["Name"]: c for c in cases}

    plt.rcParams.update({"font.size": 9.0, "axes.titlesize": 10.2})
    fig, axs = plt.subplots(2, 2, figsize=(15.2, 9.6), dpi=220)

    # Panel A: Payload Sweep (50..220 g)
    ax = axs[0, 0]
    p_cases = [c for c in cases if c["Group"] == "PayloadNominal"]
    masses = [c["MassG"] for c in p_cases]
    j2_rms = [c["J2MotorTaskRmsNm"] for c in p_cases]
    xy_err = [c["FinalXYErrorMm"] if c["FinalXYErrorMm"] is not None else np.nan for c in p_cases]
    passed = [bool(c["Passed"]) for c in p_cases]

    ax.axvspan(40, 67, color="#fee2e2", alpha=0.7, label="Below 0.65 N Table Gate (<67 g)")
    ax.axhline(0.200, color="#dc2626", linestyle="--", linewidth=1.3, label="J2 Continuous Screen (0.200 N·m)")
    l1, = ax.plot(masses, j2_rms, "-o", color="#2563eb", lw=2.0, ms=6.5, label="J2 Task RMS (N·m)")
    for m, y, ok in zip(masses, j2_rms, passed):
        ax.scatter([m], [y], color="#16a34a" if ok else "#dc2626", s=55, zorder=5)
        ax.text(m, y + 0.0055, f"{y:.3f}", ha="center", va="bottom", fontsize=7.8,
                color="#166534" if ok else "#991b1b", fontweight="bold")
    ax.set_xlabel("Payload Mass (g) [Nominal FF fixed at 120 g]")
    ax.set_ylabel("J2 Motor Task RMS Torque (N·m)", color="#1e40af")
    ax.set_ylim(0.10, 0.235)
    ax.set_xlim(42, 232)
    ax.grid(alpha=0.25, linestyle=":")

    ax2 = ax.twinx()
    l2, = ax2.plot(masses, xy_err, "--s", color="#ea580c", lw=1.6, ms=5.0, label="Place XY Error (mm)")
    ax2.set_ylabel("Final XY Placement Error (mm)", color="#9a3412")
    ax2.set_ylim(0.0, 2.0)

    ax.set_title("A. Payload Disturbance Sweep (50-220 g)", fontweight="bold", pad=8)
    h1, lb1 = ax.get_legend_handles_labels()
    h2, lb2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, lb1 + lb2, loc="center right", fontsize=7.6, framealpha=0.94)

    # Panel B: Friction Sweep (120g vs 200g)
    ax = axs[0, 1]
    f120 = [c for c in cases if c["Group"] == "FrictionNom120g"] + [by_name["Nom_120g_Anchor"]]
    f120.sort(key=lambda r: r["MuStatic"])
    f200 = [c for c in cases if c["Group"] == "FrictionNom200g"] + [by_name["Nom_200g"]]
    f200.sort(key=lambda r: r["MuStatic"])

    mu120 = [c["MuStatic"] for c in f120]
    lift120 = [c["MinCarryLiftMm"] if c["MinCarryLiftMm"] is not None else 0.0 for c in f120]
    ok120 = [bool(c["Passed"]) for c in f120]

    mu200 = [c["MuStatic"] for c in f200]
    lift200 = [c["MinCarryLiftMm"] if c["MinCarryLiftMm"] is not None else 0.0 for c in f200]
    ok200 = [bool(c["Passed"]) for c in f200]

    ax.axhline(75.0, color="#dc2626", linestyle="--", lw=1.3, label="Carry Lift Pass Floor (75 mm)")
    ax.plot(mu120, lift120, "-o", color="#2563eb", lw=2.0, label="120 g Nominal")
    ax.plot(mu200, lift200, "-^", color="#9333ea", lw=2.0, label="200 g Worst-Case")
    for x_v, y_v, ok in zip(mu120, lift120, ok120):
        ax.scatter([x_v], [y_v], color="#16a34a" if ok else "#dc2626", s=55, zorder=6)
    for x_v, y_v, ok in zip(mu200, lift200, ok200):
        ax.scatter([x_v], [y_v], color="#16a34a" if ok else "#dc2626", marker="^", s=65, zorder=6)
    ax.set_xlabel("Finger Pad Static Friction Coefficient (mu_s, mu_d = 0.8 * mu_s)")
    ax.set_ylabel("Minimum Carry Lift Height (mm)")
    ax.set_ylim(-5.0, 120.0)
    ax.set_xlim(0.17, 0.68)
    ax.set_title("B. Finger Pad Friction Boundary (120 g vs 200 g)", fontweight="bold", pad=8)
    ax.grid(alpha=0.25, linestyle=":")
    ax.legend(loc="lower right", fontsize=8.0, framealpha=0.92)

    # Panel C: Supply Voltage Sweep (22.2..25.2 V)
    ax = axs[1, 0]
    v_cases = [c for c in cases if c["Group"] == "VoltageNominal"] + [by_name["Nom_120g_Anchor"]]
    v_cases.sort(key=lambda r: r["BusV"])
    vs = [c["BusV"] for c in v_cases]
    min_bus = [c["MinBusV"] for c in v_cases]
    v_ok = [bool(c["Passed"]) for c in v_cases]

    ax.axhspan(18.0, 22.0, color="#fee2e2", alpha=0.55, label="Brownout Trip Zone (<= 22.0 V)")
    ax.axhline(22.0, color="#dc2626", linestyle="--", lw=1.4, label="BrownoutBrakeV = 22.0 V")
    ax.axhline(22.5, color="#16a34a", linestyle=":", lw=1.4, label="HealthyBusV = 22.5 V")
    ax.plot(vs, min_bus, "-o", color="#0f766e", lw=2.0, label="Minimum Loaded Bus Voltage (V)")
    for xv, yv, ok in zip(vs, min_bus, v_ok):
        ax.scatter([xv], [yv], color="#16a34a" if ok else "#dc2626", s=65, zorder=6)
        ax.text(xv, yv + 0.16, f"{yv:.2f} V\n({'PASS' if ok else 'TRIP'})",
                ha="center", va="bottom", fontsize=7.8,
                color="#166534" if ok else "#991b1b", fontweight="bold")
    ax.set_xlabel("Nominal DC Supply Voltage (V) [0.22 Ohm Feeder]")
    ax.set_ylabel("Minimum Loaded Bus Voltage (V)")
    ax.set_ylim(21.2, 26.0)
    ax.set_xlim(21.9, 25.5)
    ax.set_title("C. Supply Bus Low-Line Margin (22.2-25.2 V)", fontweight="bold", pad=8)
    ax.grid(alpha=0.25, linestyle=":")
    ax.legend(loc="lower right", fontsize=7.8, framealpha=0.92)

    # Panel D: LoadedPowerLoss Drop Across Key & Combined Worst Cases
    ax = axs[1, 1]
    pl_names = [
        ("PL_120g_Anchor", "120g\n24V\nNom"),
        ("PL_200g", "200g\n24V"),
        ("PL_220g", "220g\n24V"),
        ("PL_120g_Mu0p25", "120g\nmu=0.25"),
        ("PL_22p8V", "120g\n22.8V"),
        ("WC_PL_200g_030_228", "Worst\n200g+0.30\n+22.8V"),
        ("PL_GreasedScrew", "Greased\nScrew\n(FailSafe=0)"),
    ]
    xlabels = [lbl for _, lbl in pl_names]
    drops = [by_name[k]["CubeDropAfterOpenMm"] for k, _ in pl_names]
    oks = [bool(by_name[k]["Passed"]) for k, _ in pl_names]

    xb = np.arange(len(pl_names))
    colors = ["#2563eb" if ok else "#dc2626" for ok in oks]
    # Use log/capped visual bar or symlog so 4.8 mm and 103.3 mm are both clearly legible!
    bars = ax.bar(xb, drops, 0.56, color=colors)
    ax.axhline(5.0, color="#dc2626", linestyle="--", lw=1.4, label="Max Allowed Drop (5.0 mm)")
    ax.set_yscale("log")
    ax.set_ylim(1.0, 220.0)
    ax.set_xticks(xb)
    ax.set_xticklabels(xlabels, fontsize=7.9)
    ax.set_ylabel("Workpiece Drop After Supply Cut (mm, log)")
    ax.set_title("D. Loaded Power-Loss Retention Across Worst Cases", fontweight="bold", pad=8)
    ax.grid(axis="y", which="both", alpha=0.25, linestyle=":")
    ax.legend(loc="upper left", fontsize=8.0, framealpha=0.92)
    for bar, val, ok in zip(bars, drops, oks):
        ax.text(
            bar.get_x() + bar.get_width() / 2, val * 1.12, f"{val:.2f}\nmm",
            ha="center", va="bottom", fontsize=7.6, fontweight="bold",
            color="#1e3a8a" if ok else "#991b1b",
        )

    fig.suptitle(
        "Milestone B3: Closed-Loop Simscape SystemSim Parameter Sweep & Robustness Boundaries",
        fontsize=12.5, fontweight="bold", y=1.00,
    )
    fig.tight_layout()
    out_path = OUTPUT / "b3-parameter-sweep-envelope.png"
    fig.savefig(out_path, dpi=220, bbox_inches="tight")
    plt.close(fig)
    return out_path


def plot_screw_and_matrix(sweep_data: dict, screw: dict) -> Path:
    """Plot left: Tr8x2 friction angle & efficiency; right: 27-case pass/fail boundary map."""
    plt.rcParams.update({"font.size": 9.0, "axes.titlesize": 10.5})
    fig, (ax_sc, ax_tbl) = plt.subplots(1, 2, figsize=(15.4, 5.8), dpi=220, gridspec_kw={"width_ratios": [1.05, 1.25]})

    curve = screw["SweepCurve"]
    mus = [r["MuScrew"] for r in curve]
    rhos = [r["FrictionAnglePrimeDeg"] for r in curve]
    etas = [r["ForwardEfficiencyPct"] for r in curve]
    lam = screw["LeadAngleDeg"]
    mu_crit = screw["CriticalSelfLockFriction"]

    ax_sc.axvspan(0.06, mu_crit, color="#fee2e2", alpha=0.65, label=f"Back-Drive Risk (mu < {mu_crit:.4f})")
    ax_sc.axvspan(0.10, 0.16, color="#dcfce7", alpha=0.55, label="Dry Ti/Bronze Self-Lock Zone (0.10-0.16)")
    ax_sc.axhline(lam, color="#b91c1c", linestyle="--", lw=1.4, label=f"Lead Angle lambda = {lam:.2f} deg")
    ax_sc.axvline(mu_crit, color="#b91c1c", linestyle=":", lw=1.4)
    l1, = ax_sc.plot(mus, rhos, "-o", color="#1d4ed8", lw=2.0, ms=4.5, label="Equiv. Friction Angle rho' (deg)")
    ax_sc.set_xlabel("Tr8x2 Thread Friction Coefficient (mu_screw)")
    ax_sc.set_ylabel("Friction Angle rho' vs Lead Angle lambda (deg)", color="#1e3a8a")
    ax_sc.set_xlim(0.058, 0.162)
    ax_sc.set_ylim(2.5, 11.5)
    ax_sc.grid(alpha=0.25, linestyle=":")

    ax_sc2 = ax_sc.twinx()
    l2, = ax_sc2.plot(mus, etas, "--s", color="#d97706", lw=1.8, ms=4.2, label="Forward Screw Efficiency (%)")
    ax_sc2.set_ylabel("Forward Screw Efficiency (%)", color="#92400e")
    ax_sc2.set_ylim(25.0, 68.0)

    ax_sc.set_title("A. DIN 103 Tr8x2 Opposed Screw Self-Lock Boundary", fontweight="bold", pad=8)
    ax_sc.legend(loc="upper left", fontsize=7.6, framealpha=0.92)
    ax_sc2.legend([l2], ["Forward Efficiency (%)"], loc="lower right", fontsize=7.8, framealpha=0.92)

    # Right panel: crisp visual status table of all B3 sweep groups
    cases = sweep_data["Cases"]
    n = len(cases)
    ax_tbl.axis("off")
    ax_tbl.set_title(f"B. Full {n}-Case Closed-Loop Sweep Verdict Summary", fontweight="bold", pad=10, y=0.98)

    col_labels = ["Scenario", "Mass", "mu_pad", "Bus V", "Result", "Key Metric / Reason"]
    table_rows = []
    cell_colors = []
    for c in cases:
        ok = bool(c["Passed"])
        if c["Mode"] == "Nominal":
            metric = (
                f"XY={c['FinalXYErrorMm']:.2f}mm, J2={c['J2MotorTaskRmsNm']:.3f}Nm"
                if ok and c["FinalXYErrorMm"] is not None
                else c["StatusNote"]
            )
        else:
            metric = (
                f"Drop={c['CubeDropAfterOpenMm']:.2f}mm, Hold={c['HoldUpMs']:.0f}ms"
                if ok
                else c["StatusNote"]
            )
        table_rows.append([
            c["Name"],
            f"{c['MassG']}g",
            f"{c['MuStatic']:.2f}",
            f"{c['BusV']:.1f}V",
            "PASS" if ok else "FAIL",
            metric,
        ])
        bg = "#f0fdf4" if ok else "#fef2f2"
        cell_colors.append([bg, bg, bg, bg, "#bbf7d0" if ok else "#fecaca", bg])

    tbl = ax_tbl.table(
        cellText=table_rows,
        colLabels=col_labels,
        cellColours=cell_colors,
        colColours=["#e2e8f0"] * 6,
        colWidths=[0.24, 0.08, 0.08, 0.08, 0.08, 0.44],
        bbox=[0.0, 0.0, 1.0, 0.94],
        cellLoc="left",
    )
    tbl.auto_set_font_size(False)
    tbl.set_fontsize(6.8)
    for (r_idx, c_idx), cell in tbl.get_celld().items():
        cell.set_edgecolor("#cbd5e1")
        cell.set_linewidth(0.5)
        if r_idx == 0:
            cell.set_text_props(weight="bold", color="#0f172a")
        elif c_idx == 4:
            cell.set_text_props(weight="bold", color="#166534" if cell.get_text().get_text() == "PASS" else "#991b1b")

    fig.tight_layout()
    out_path = OUTPUT / "b3-screw-selflock-and-worstcase.png"
    fig.savefig(out_path, dpi=220, bbox_inches="tight")
    plt.close(fig)
    return out_path


def main() -> None:
    sweep_data = json.loads((OUTPUT / "b3_system_sweep.json").read_text(encoding="utf-8"))
    b1 = json.loads((OUTPUT / "b1_baseline_decision.json").read_text(encoding="utf-8"))
    b2 = json.loads((OUTPUT / "b2_structural_fea.json").read_text(encoding="utf-8"))

    screw = analyze_tr8x2_screw()
    soe = synthesize_soe(sweep_data, b1, b2, screw)
    soe_path = OUTPUT / "b3_safety_operating_envelope.json"
    soe_path.write_text(json.dumps(soe, indent=2) + "\n", encoding="utf-8")

    p1 = plot_sweep_envelope(sweep_data)
    p2 = plot_screw_and_matrix(sweep_data, screw)
    print(f"[B3] Wrote {soe_path}, {p1}, and {p2} ({soe['PassedSweepCases']}/{soe['TotalSimscapeSweepCases']} sweep cases passed)")


if __name__ == "__main__":
    main()
