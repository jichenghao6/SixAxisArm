"""Milestone C2 Visualization: 100-Pose DLS IK Benchmark + 7-Task Multi-Pose Simscape Results."""

from __future__ import annotations

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "output"


def main() -> None:
    bench = json.loads((OUTPUT / "c2_ik_benchmark.json").read_text(encoding="utf-8"))
    sim_res = json.loads((OUTPUT / "c2_multipose_sim_results.json").read_text(encoding="utf-8"))
    results = sim_res["Results"]

    plt.rcParams.update({"font.size": 9.0, "axes.titlesize": 10.3})
    fig, axs = plt.subplots(2, 2, figsize=(15.4, 9.6), dpi=220)

    # Panel A: 100-pose DLS IK convergence scatter
    ax = axs[0, 0]
    samples = bench["Samples"]
    solve_ms = [s["solve_ms"] for s in samples]
    pos_err = [max(s["pos_err_mm"], 1e-6) for s in samples]
    sigmas = [s["sigma_min"] for s in samples]
    sc = ax.scatter(solve_ms, pos_err, c=sigmas, cmap="viridis", s=42, edgecolors="k", linewidths=0.4, alpha=0.9)
    ax.axhline(0.1, color="#dc2626", linestyle="--", lw=1.3, label="Pos Tolerance (0.10 mm)")
    ax.set_yscale("log")
    ax.set_ylim(1e-6, 0.5)
    ax.set_xlabel("IK Solve Time (ms)")
    ax.set_ylabel("Residual Position Error (mm, log)")
    cold = bench.get("ColdStartBenchmark", {})
    cold_txt = (
        f" | Cold {cold.get('ConvergenceRatePct', 0):.0f}% ({cold.get('MeanSolveMs', 0)} ms)"
        if cold else ""
    )
    ax.set_title(
        f"A. 100-Pose 6-DOF DLS IK (Warm {bench['ConvergenceRatePct']:.0f}% / {bench['MeanSolveMs']} ms{cold_txt})",
        fontweight="bold", pad=8,
    )
    ax.grid(alpha=0.25, linestyle=":")
    ax.legend(loc="lower right", fontsize=8.0, framealpha=0.94)
    cb = fig.colorbar(sc, ax=ax, fraction=0.046, pad=0.03)
    cb.set_label("Min Singular Value sigma_min", fontsize=8.0)

    sing = bench["SingularityStressTest"]
    ax.text(
        0.03, 0.96,
        f"Singularity Test (q5=0.005 rad):\n"
        f"sigma_min={sing['SigmaMinAtSingularity']:.4f}\n"
        f"||dq||={sing['JointStepNormRad']:.3f} rad (bounded)",
        transform=ax.transAxes, va="top", ha="left", fontsize=8.0,
        bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="#94a3b8", alpha=0.92),
    )

    # Panel B: Worktable XY Map of 7 Pick->Place Tasks + SOE Envelopes
    ax = axs[0, 1]
    ax.add_patch(Circle((0.0, 0.0), 155.0, fill=False, ec="#64748b", ls="--", lw=1.2, label="Base Keepout (155 mm)"))
    ax.add_patch(Circle((0.0, 0.0), 245.0, fill=False, ec="#2563eb", ls="-.", lw=1.4, label="Track A 20:1 Thermal (245 mm)"))
    ax.add_patch(Circle((0.0, 0.0), 340.0, fill=False, ec="#16a34a", ls=":", lw=1.5, label="Track B 40:1 Table Bound (340 mm)"))

    cmap_tasks = plt.cm.tab10(np.linspace(0, 0.85, len(results)))
    for idx, (r, col) in enumerate(zip(results, cmap_tasks)):
        px, py = r["PickXY"][0] * 1000.0, r["PickXY"][1] * 1000.0
        qx, qy = r["PlaceXY"][0] * 1000.0, r["PlaceXY"][1] * 1000.0
        ax.scatter([px], [py], color=col, marker="o", s=55, zorder=5)
        ax.scatter([qx], [qy], color=col, marker="^", s=65, zorder=5)
        ax.annotate(
            "", xy=(qx, qy), xytext=(px, py),
            arrowprops=dict(arrowstyle="->", color=col, lw=1.8, shrinkA=4, shrinkB=4),
        )
        ax.text(qx + 6, qy + 4, f"T{idx+1} ({r['MassG']}g, {r['YawPlaceDeg']:+.0f}°)", fontsize=7.6, color=col, fontweight="bold")

    # Mark rejected 310 mm Track A point & rejected keepout chord
    ax.scatter([295.0], [95.0], color="#dc2626", marker="x", s=85, linewidths=2.2, zorder=6, label="Rejected 20:1 (310 mm)")
    ax.plot([160.0, 60.0], [-140.0, 160.0], color="#dc2626", ls="--", lw=1.4, label="Rejected Chord (107.5 mm < 155 mm)")
    ax.set_aspect("equal")
    ax.set_xlim(-20, 390)
    ax.set_ylim(-170, 260)
    ax.set_xlabel("World X (mm)")
    ax.set_ylabel("World Y (mm)")
    ax.set_title(f"B. {len(results)} Verified Transfers (ElectricalSim) & SOE Keepout Gates", fontweight="bold", pad=8)
    ax.grid(alpha=0.25, linestyle=":")
    ax.legend(loc="lower left", fontsize=7.3, framealpha=0.93)

    # Panel C: Closed-loop Simscape Final XY Error & Max Tracking Error
    ax = axs[1, 0]
    tlabels = [f"T{i+1}\n({'20:1' if r['RatioJ2']<30 else '40:1'})" for i, r in enumerate(results)]
    xy_errs = [r["FinalXYErrorMm"] for r in results]
    tr_errs = [r["MaxToolTrackingErrorMm"] for r in results]
    xb = np.arange(len(results))
    w = 0.36
    b1 = ax.bar(xb - w / 2, xy_errs, w, color="#2563eb", label="Final Placement XY Err (target < 3.0 mm)")
    b2 = ax.bar(xb + w / 2, tr_errs, w, color="#0d9488", label="Max Tool Tracking Err (target < 3.5 mm)")
    ax.axhline(3.0, color="#1d4ed8", ls="--", lw=1.2)
    ax.axhline(3.5, color="#0f766e", ls=":", lw=1.3)
    ax.set_xticks(xb)
    ax.set_xticklabels(tlabels, fontsize=8.3)
    ax.set_ylim(0.0, max(max(tr_errs) * 1.35, 4.0))
    ax.set_ylabel("Closed-Loop Simscape Error (mm)")
    ax.set_title("C. ElectricalSim 7-Axis Placement & Tracking Accuracy", fontweight="bold", pad=8)
    ax.grid(axis="y", alpha=0.25, linestyle=":")
    ax.legend(loc="upper left", fontsize=7.8, framealpha=0.94)
    for bar, v in zip(b1, xy_errs):
        ax.text(bar.get_x() + bar.get_width() / 2, v + 0.06, f"{v:.2f}", ha="center", va="bottom", fontsize=7.4, fontweight="bold", color="#1e3a8a")
    for bar, v in zip(b2, tr_errs):
        ax.text(bar.get_x() + bar.get_width() / 2, v + 0.06, f"{v:.2f}", ha="center", va="bottom", fontsize=7.4, fontweight="bold", color="#115e59")

    # Panel D: Python RNE Predicted vs Simscape Actual J2 Motor RMS
    ax = axs[1, 1]
    pred_rms = [r["PredictedJ2MotorRmsNm"] for r in results]
    act_rms = [r["ActualJ2MotorRmsNm"] for r in results]
    b3 = ax.bar(xb - w / 2, pred_rms, w, color="#94a3b8", label="Python URDF RNE Predicted J2 RMS")
    b4 = ax.bar(xb + w / 2, act_rms, w, color="#ea580c", label="Simscape Closed-Loop Actual J2 RMS")
    ax.axhline(0.200, color="#dc2626", ls="--", lw=1.4, label="Motor Thermal Screen (0.200 N·m)")
    ax.axhline(0.180, color="#2563eb", ls=":", lw=1.4, label="10% Thermal Target (0.180 N·m)")
    ax.set_xticks(xb)
    ax.set_xticklabels(tlabels, fontsize=8.3)
    ax.set_ylim(0.0, 0.235)
    ax.set_ylabel("J2 Motor RMS Torque (N·m)")
    ax.set_title("D. J2 Thermal Margin Parity (Python RNE vs ElectricalSim)", fontweight="bold", pad=8)
    ax.grid(axis="y", alpha=0.25, linestyle=":")
    ax.legend(loc="upper right", fontsize=7.7, framealpha=0.94)
    for bar, v in zip(b4, act_rms):
        ax.text(bar.get_x() + bar.get_width() / 2, v + 0.004, f"{v:.3f}", ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#9a3412")

    fig.suptitle(f"Milestone C2 (Phase 2): Universal 6-DOF DLS IK, SOE Keepout & {len(results)}-Task ElectricalSim Validation", fontsize=12.4, fontweight="bold", y=1.00)
    fig.tight_layout()
    out_png = OUTPUT / "c2-ik-and-multipose-validation.png"
    fig.savefig(out_png, dpi=220, bbox_inches="tight")
    plt.close(fig)
    print(f"[C2] Generated {out_png}")


if __name__ == "__main__":
    main()
