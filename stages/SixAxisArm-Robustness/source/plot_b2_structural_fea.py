"""Milestone B2 Visualization: Real-Geometry FEA Stress Contours, Safety Factors & Tip Compliance."""

from __future__ import annotations

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "output"


def plot_stress_maps(summary: dict, fields: np.lib.npyio.NpzFile) -> Path:
    """Plot 3-panel von Mises stress heatmaps on the voxelized SolidWorks STL projections."""
    plt.rcParams.update({"font.size": 9.5, "axes.titlesize": 10.5})
    fig, axes = plt.subplots(1, 3, figsize=(16.5, 5.2), dpi=220)

    panels = [
        (
            axes[0],
            fields["tc_x"],
            fields["tc_y"],
            fields["tc_field"],
            fields["tc_peak_xy"],
            float(fields["tc_peak_vm"]),
            "A. ToolCarrier_J6Yoke (PA12-CF15, XY)\n3.5g Shock + 28 N Clamp | Sy=75(XY)/55(Z) MPa",
            "X (mm)",
            "Y (mm)",
            f"SF_XY={summary['ToolCarrier_J6Yoke']['Shock_3p5g_200g_28NClamp']['SafetyFactor_XY_75MPa']:.2f}\n"
            f"SF_Z={summary['ToolCarrier_J6Yoke']['Shock_3p5g_200g_28NClamp']['SafetyFactor_Z_55MPa']:.2f}\n"
            f"Max disp={summary['ToolCarrier_J6Yoke']['Shock_3p5g_200g_28NClamp']['MaxDisplacementMm']:.2f} mm (disp)",
            (0.03, 0.97),
            "top",
        ),
        (
            axes[1],
            fields["wp_x"],
            fields["wp_y"],
            fields["wp_field"],
            fields["wp_peak_xy"],
            float(fields["wp_peak_vm"]),
            "B. WristPitch_J6Housing (6061-T6, XZ)\n3.5g Shock + 25 N Stall Mesh | Sy=276 MPa",
            "X (mm)",
            "Z (mm)",
            f"SF={summary['WristPitch_J6Housing']['Shock_3p5g_200g_Stall25N']['SafetyFactor_276MPa']:.2f}\n"
            f"P99={summary['WristPitch_J6Housing']['Shock_3p5g_200g_Stall25N']['P99VonMisesMPa']:.1f} MPa\n"
            f"Max disp={summary['WristPitch_J6Housing']['Shock_3p5g_200g_Stall25N']['MaxDisplacementMm']:.3f} mm",
            (0.03, 0.97),
            "top",
        ),
        (
            axes[2],
            fields["mp_x"],
            fields["mp_y"],
            fields["mp_field"],
            fields["mp_peak_xy"],
            float(fields["mp_peak_vm"]),
            "C. GT3_MotorPlate (6061-T6, XY)\nBrake Shock 6.942 N·m (284.5 N Belt) | Sy=276 MPa",
            "X (mm)",
            "Y (mm)",
            f"SF={summary['GT3_MotorPlate']['EmergencyBrake_UncoordinatedShock']['SafetyFactor_276MPa']:.2f}\n"
            f"Mx={summary['GT3_MotorPlate']['EmergencyBrake_UncoordinatedShock']['Loads']['OutOfPlaneMomentMxNm']:.2f} N·m\n"
            f"Max disp={summary['GT3_MotorPlate']['EmergencyBrake_UncoordinatedShock']['MaxDisplacementMm']:.4f} mm",
            (0.03, 0.03),
            "bottom",
        ),
    ]

    for ax, xs, ys, fld, peak_xy, peak_vm, title, xlab, ylab, note, box_pos, va in panels:
        dx = float(xs[1] - xs[0]) * 0.5 if len(xs) > 1 else 0.5
        dy = float(ys[1] - ys[0]) * 0.5 if len(ys) > 1 else 0.5
        extent = [float(xs[0] - dx), float(xs[-1] + dx), float(ys[0] - dy), float(ys[-1] + dy)]
        cmap = plt.cm.inferno.copy()
        cmap.set_bad(color="#f1f4f8")
        im = ax.imshow(
            np.ma.masked_invalid(fld),
            origin="lower",
            extent=extent,
            aspect="equal",
            cmap=cmap,
            vmin=0.0,
            vmax=max(peak_vm * 1.02, 1.0),
        )
        ax.scatter(
            [peak_xy[0]], [peak_xy[1]],
            s=95, facecolors="none", edgecolors="#00e5ff", linewidths=2.0, zorder=5,
        )
        # Offset hotspot text away from boundary
        x_mid = 0.5 * (extent[0] + extent[1])
        y_mid = 0.5 * (extent[2] + extent[3])
        dx_off = 10 if peak_xy[0] < x_mid else -14
        dy_off = 10 if peak_xy[1] < y_mid else -14
        ha_txt = "left" if dx_off > 0 else "right"
        ax.annotate(
            f"Peak {peak_vm:.1f} MPa",
            xy=(peak_xy[0], peak_xy[1]),
            xytext=(dx_off, dy_off),
            textcoords="offset points",
            color="#005566",
            fontsize=8.5,
            fontweight="bold",
            ha=ha_txt,
            bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#00b8d4", alpha=0.92),
            arrowprops=dict(arrowstyle="->", color="#00b8d4", lw=1.3),
            zorder=6,
        )
        ax.text(
            box_pos[0], box_pos[1], note,
            transform=ax.transAxes, va=va, ha="left", fontsize=8.3,
            bbox=dict(boxstyle="round,pad=0.35", fc="white", ec="#cbd5e1", alpha=0.92),
        )
        ax.set_title(title, fontweight="bold", pad=8)
        ax.set_xlabel(xlab)
        ax.set_ylabel(ylab)
        ax.grid(alpha=0.22, linestyle=":")
        cb = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.03)
        cb.set_label("von Mises Stress (MPa)", fontsize=8.5)

    fig.suptitle(
        "Milestone B2: 3D H8-I9 Incompatible-Modes FEA on Native SolidWorks Geometries (Emergency-Brake Shock)",
        fontsize=12.5, fontweight="bold", y=1.01,
    )
    fig.tight_layout()
    out_path = OUTPUT / "b2-structural-stress-and-deflection.png"
    fig.savefig(out_path, dpi=220, bbox_inches="tight")
    plt.close(fig)
    return out_path


def plot_sf_and_compliance(summary: dict) -> Path:
    """Plot left: Static vs Shock Safety Factors; right: Full-Arm Elastic Tip Deflection Breakdown."""
    plt.rcParams.update({"font.size": 9.5, "axes.titlesize": 10.8})
    fig, (ax_sf, ax_comp) = plt.subplots(1, 2, figsize=(15.0, 5.4), dpi=220)

    # Left: Safety factors (cap bar height smoothly with log or broken scale? No, clean log y-scale handles 1.5 .. 275 cleanly!)
    tc = summary["ToolCarrier_J6Yoke"]
    wp = summary["WristPitch_J6Housing"]
    mp = summary["GT3_MotorPlate"]
    st = summary["GT3_Standoffs_4xM4"]
    ls = summary["Gripper_Tr8x2_LeadScrew"]

    labels = [
        "ToolCarrier\nPA12-CF15 (XY)",
        "ToolCarrier\nPA12-CF15 (Z-layer)",
        "WristPitch\n6061-T6",
        "GT3 MotorPlate\n6061-T6 (4 mm)",
        "GT3 4xM4 Bolts\nGrade 12.9",
        "Tr8x2 Screw\nTi-6Al-4V",
    ]
    sf_static = [
        tc["Static_1g_200g_28NClamp"]["SafetyFactor_XY_75MPa"],
        tc["Static_1g_200g_28NClamp"]["SafetyFactor_Z_55MPa"],
        wp["Static_1g_200g"]["SafetyFactor_276MPa"],
        mp["ControlledStop_NominalPeak"]["SafetyFactor_276MPa"],
        st["NominalPeak"]["BoltSafetyFactor_Grade12p9"],
        ls["StaticSafetyFactor"],
    ]
    sf_shock = [
        tc["Shock_3p5g_200g_28NClamp"]["SafetyFactor_XY_75MPa"],
        tc["Shock_3p5g_200g_28NClamp"]["SafetyFactor_Z_55MPa"],
        wp["Shock_3p5g_200g_Stall25N"]["SafetyFactor_276MPa"],
        mp["EmergencyBrake_UncoordinatedShock"]["SafetyFactor_276MPa"],
        st["BrakeShock"]["BoltSafetyFactor_Grade12p9"],
        ls["ShockSafetyFactor"],
    ]

    x = np.arange(len(labels))
    w = 0.36
    b1 = ax_sf.bar(x - w / 2, sf_static, w, color="#2563eb", label="Static / Nominal Peak (target >= 2.5)")
    b2 = ax_sf.bar(x + w / 2, sf_shock, w, color="#ea580c", label="Emergency-Brake Shock (target >= 1.8)")
    ax_sf.axhline(2.5, color="#1d4ed8", linestyle="--", linewidth=1.3, label="Static SF min = 2.5")
    ax_sf.axhline(1.8, color="#c2410c", linestyle=":", linewidth=1.5, label="Shock SF min = 1.8")
    ax_sf.set_yscale("log")
    ax_sf.set_ylim(0.85, 750.0)
    ax_sf.set_xticks(x)
    ax_sf.set_xticklabels(labels, fontsize=8.3)
    ax_sf.set_ylabel("Safety Factor (log scale)")
    ax_sf.set_title("A. Structural Safety Factors vs Acceptance Thresholds", fontweight="bold", pad=10)
    ax_sf.grid(axis="y", which="both", alpha=0.25, linestyle=":")
    ax_sf.legend(loc="upper left", fontsize=8.0, framealpha=0.95)

    for bar, val, tgt in zip(b1, sf_static, [2.5] * len(sf_static)):
        col = "#b91c1c" if val < tgt else "#1e3a8a"
        mult = 1.18 if val < 4.0 else 1.10
        ax_sf.text(
            bar.get_x() + bar.get_width() / 2, val * mult, f"{val:.1f}x" if val >= 10 else f"{val:.2f}x",
            ha="center", va="bottom", fontsize=7.6, fontweight="bold", color=col,
            bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.8),
        )
    for bar, val, tgt in zip(b2, sf_shock, [1.8] * len(sf_shock)):
        col = "#b91c1c" if val < tgt else "#9a3412"
        mult = 1.08 if val < 4.0 else 1.10
        ax_sf.text(
            bar.get_x() + bar.get_width() / 2, val * mult, f"{val:.1f}x" if val >= 10 else f"{val:.2f}x",
            ha="center", va="bottom", fontsize=7.6, fontweight="bold", color=col,
            bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.8),
        )

    # Right: Full-Arm Elastic Tip Deflection Budget (0g, 120g, 200g) + Incremental Payload Droop
    comp = summary["FullArmComplianceAndFrequency"]
    cases = [comp["Payload_0g"], comp["Payload_120g"], comp["Payload_200g"]]
    case_names = ["0 g (Self-Weight)", "120 g (Nominal)", "200 g (Worst-Case)"]
    parts_order = [
        ("J2_GT3_Belt", "J2 GT3 Belt (9 mm)", "#0284c7"),
        ("WristPitch_J6Housing", "WristPitch (6061-T6)", "#f59e0b"),
        ("ToolCarrier_PA12CF15", "ToolCarrier (PA12-CF15)", "#ef4444"),
        ("UpperArm_Forearm_6061", "Upper+Forearm (6061-T6)", "#10b981"),
        ("GT3_MotorPlate", "GT3 MotorPlate (6061-T6)", "#6366f1"),
    ]

    xc = np.arange(len(cases))
    bottom = np.zeros(len(cases))
    for key, label, color in parts_order:
        vals = np.array([c_item["BreakdownMm"][key] for c_item in cases])
        ax_comp.bar(xc, vals, 0.44, bottom=bottom, color=color, label=label)
        bottom += vals

    # Also plot incremental payload sag delta bars next to 120 g and 200 g
    inc_vals = [c_item["IncrementalPayloadSagMm"] for c_item in cases]
    ax_comp.bar(
        xc[1:] + 0.30, inc_vals[1:], 0.20, color="#111827", alpha=0.82,
        label="Incremental Payload Droop (delta from 0 g)",
    )
    ax_comp.axhline(0.25, color="#dc2626", linestyle="--", linewidth=1.4, label="Payload Droop Target (0.25 mm)")

    for i, c_item in enumerate(cases):
        tot = c_item["TotalStaticSagMm"]
        f1 = c_item["FirstNaturalFrequencyHz"]
        ax_comp.text(
            xc[i], tot + 0.06, f"Total {tot:.2f} mm\nf1 = {f1:.1f} Hz",
            ha="center", va="bottom", fontsize=8.4, fontweight="bold", color="#1e293b",
        )
        if i > 0:
            ax_comp.text(
                xc[i] + 0.30, inc_vals[i] + 0.05, f"+{inc_vals[i]:.3f}\nmm",
                ha="center", va="bottom", fontsize=8.0, fontweight="bold", color="#b91c1c",
            )

    ax_comp.set_xticks(xc)
    ax_comp.set_xticklabels(case_names, fontsize=9.0)
    ax_comp.set_xlim(-0.45, 2.65)
    ax_comp.set_ylim(0.0, max(5.2, float(bottom.max()) * 1.25))
    ax_comp.set_ylabel("Elastic Tip Sag at 355 mm Horizontal Reach (mm)")
    ax_comp.set_title("B. Cumulative Elastic Tip Compliance & First Mode f1", fontweight="bold", pad=10)
    ax_comp.grid(axis="y", alpha=0.25, linestyle=":")
    ax_comp.legend(loc="upper center", fontsize=7.8, framealpha=0.95, ncol=2)

    fig.tight_layout()
    out_path = OUTPUT / "b2-safety-factor-and-tip-compliance.png"
    fig.savefig(out_path, dpi=220, bbox_inches="tight")
    plt.close(fig)
    return out_path


def main() -> None:
    summary = json.loads((OUTPUT / "b2_structural_fea.json").read_text(encoding="utf-8"))
    with np.load(OUTPUT / "b2_fea_fields.npz") as fields:
        p1 = plot_stress_maps(summary, fields)
    p2 = plot_sf_and_compliance(summary)
    print(f"[B2] Generated {p1} and {p2}")


if __name__ == "__main__":
    main()
