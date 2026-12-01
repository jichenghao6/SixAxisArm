"""Generate Milestone B1 J2 workspace thermal map and mitigation comparison plots."""

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "output"


def main():
    ws_data = json.loads((OUT / "b1_workspace_and_decomposition.json").read_text(encoding="utf-8-sig"))
    sim_data = json.loads((OUT / "b1_j2_thermal_sim.json").read_text(encoding="utf-8-sig"))
    trace_rows = list(csv.DictReader((OUT / "b1_j2_thermal_traces.csv").open(encoding="utf-8-sig")))

    rs = np.array(ws_data["WorkspaceGrid"]["R_m"]) * 1000.0
    zs = np.array(ws_data["WorkspaceGrid"]["Z_m"]) * 1000.0

    # Figure 1: 2D (r, z) J2 static motor thermal envelope for 0 g, 120 g, 200 g (20:1 MGL17-G5)
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.8), sharey=True)
    for ax, pay in zip(axes, ("0", "120", "200")):
        grid = np.array([[np.nan if v is None else v for v in row] for row in ws_data["WorkspaceMaps"][pay]["Motor20to1_Nm"]])
        cf = ax.contourf(rs, zs, grid, levels=np.linspace(0.0, 0.30, 16), cmap="RdYlGn_r", extend="max")
        ax.contour(rs, zs, grid, levels=[0.180, 0.200], colors=["#0b5394", "#b71c1c"], linestyles=["--", "-"], linewidths=[1.8, 2.2])
        r_pick_mm = float(np.hypot(250.0, 90.0))
        r_place_mm = float(np.hypot(232.0, 184.0))
        ax.scatter([r_pick_mm, r_place_mm], [31, 31], c="black", marker="x", s=45, zorder=5,
                   label=f"Pick/Place r=({r_pick_mm:.0f}/{r_place_mm:.0f}, z=31)")
        s = ws_data["WorkspaceSummary"][f"Payload_{pay}g"]
        ax.set_title(f"Payload {pay} g (20:1)\n<=0.180 Nm: {s['SafeMargin10Pct_20to1_Ratio']*100:.1f}% | MaxR={s['SafeMargin10Pct_20to1_MaxReachMm']:.0f} mm", fontsize=10)
        ax.set_xlabel("Radial Reach r (mm)")
        ax.grid(alpha=0.25, linestyle=":")
        if pay == "0":
            ax.set_ylabel("Wrist Pad Height z (mm)")
            ax.legend(loc="upper right", fontsize=8)
    cbar = fig.colorbar(cf, ax=axes, shrink=0.9, pad=0.02)
    cbar.set_label("Static J2 Motor Torque (N m) | -- 0.180 (10% margin), - 0.200 (limit)")
    fig.suptitle("B1: J2 Reachable Workspace Static Thermal Envelope (0 g / 120 g / 200 g Payloads)", fontsize=12, fontweight="bold", y=1.03)
    fig.savefig(OUT / "b1-j2-workspace-thermal-map.png", dpi=180, bbox_inches="tight")
    plt.close(fig)

    # Figure 2: Closed-loop Simscape J2 motor torque traces + bar comparison across strategies
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.2, 4.9), gridspec_kw={"width_ratios": [1.3, 1.05]})
    def col(name):
        return np.array([np.nan if r[name] in ("", "NaN", "nan") else float(r[name]) for r in trace_rows])

    for idx, (label, tk, mk, c) in enumerate([
        ("Baseline 20:1 (8.90 s)", "t1", "m1", "#d32f2f"),
        ("Slowed 1.25x (11.13 s)", "t2", "m2", "#f57c00"),
        ("Zero-HW Folded + Home (10.20 s)", "t3", "m3", "#1976d2"),
        ("MGL17-G10 40:1 Drop-in (8.90 s)", "t4", "m4", "#2e7d32"),
    ]):
        t = col(tk)
        m = col(mk)
        mask = np.isfinite(t) & np.isfinite(m)
        ax1.plot(t[mask], np.abs(m[mask]), label=label, color=c, lw=1.7)
    ax1.axhline(0.200, color="black", ls="-", lw=1.3, label="Continuous Screen 0.200 N m")
    ax1.axhline(0.180, color="#0b5394", ls="--", lw=1.1, label="10% Margin Target 0.180 N m")
    ax1.set_ylim(0.05, 0.265)
    ax1.set_title("Closed-Loop Simscape |J2 Motor Torque| Profile")
    ax1.set_xlabel("Cycle Time (s)")
    ax1.set_ylabel("|J2 Motor Torque| (N m)")
    ax1.grid(alpha=0.25, ls=":")
    ax1.legend(loc="lower left", fontsize=8)

    standby15 = ws_data["AnalyticalMitigationOptions"]["BrakeStandbyRmsNm"]["BrakeStandby_15pct"]
    names = [
        "Baseline\n20:1",
        "Slowed\n1.25x",
        "Brake Idle\n15% Off",
        "Folded\n+ Home",
        "MGL17-G10\n40:1",
    ]
    rms_vals = [
        sim_data["Baseline_20to1"]["MotorRmsTorqueNm"],
        sim_data["Slowed_1p25x_20to1"]["MotorRmsTorqueNm"],
        standby15,
        sim_data["ShapedCycle_20to1"]["MotorRmsTorqueNm"],
        sim_data["GearboxUpgrade_MGL17G10_40to1"]["MotorRmsTorqueNm"],
    ]
    colors = ["#d32f2f", "#f57c00", "#8e24aa", "#1976d2", "#2e7d32"]
    bars = ax2.bar(names, rms_vals, color=colors, width=0.55)
    ax2.axhline(0.200, color="black", ls="-", lw=1.3)
    ax2.axhline(0.180, color="#0b5394", ls="--", lw=1.1)
    for b, val in zip(bars, rms_vals):
        marg = 100.0 * (0.200 - val) / 0.200
        ax2.text(b.get_x() + b.get_width() / 2.0, val + 0.004, f"{val:.4f}\n({marg:+.1f}%)", ha="center", va="bottom", fontsize=8)
    ax2.tick_params(axis="x", labelsize=8.5)
    ax2.set_ylim(0, 0.235)
    ax2.set_title("J2 Motor RMS Torque & Thermal Margin vs 0.200 N m")
    ax2.set_ylabel("Motor RMS Torque (N m)")
    ax2.grid(axis="y", alpha=0.25, ls=":")
    fig.suptitle("Milestone B1: J2 Thermal Margin Optimization Comparison", fontsize=12, fontweight="bold")
    fig.savefig(OUT / "b1-j2-thermal-mitigation-comparison.png", dpi=180, bbox_inches="tight")
    plt.close(fig)
    print("Saved B1 figures cleanly.")


if __name__ == "__main__":
    main()
