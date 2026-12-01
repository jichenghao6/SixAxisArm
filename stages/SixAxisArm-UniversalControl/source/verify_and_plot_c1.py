"""Milestone C1: Cross-check Python SixAxisURDFModel against MATLAB reference cases & render C1 figure."""

from __future__ import annotations

import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from kinematics_dynamics import SixAxisURDFModel


ROOT = Path(__file__).resolve().parents[1]
URDF_PATH = ROOT / "urdf" / "SixAxisArm.urdf"
OUTPUT = ROOT / "output"


def rot_err_rad(r1: np.ndarray, r2: np.ndarray) -> float:
    tr = max(-1.0, min(1.0, 0.5 * (float(np.trace(r1.T @ r2)) - 1.0)))
    return math.acos(tr)


def main() -> None:
    model = SixAxisURDFModel(URDF_PATH)
    matlab_cases = json.loads((OUTPUT / "c1_matlab_reference_cases.json").read_text(encoding="utf-8"))["Cases"]
    matlab_urdf = json.loads((OUTPUT / "c1_matlab_urdf_parity.json").read_text(encoding="utf-8"))

    fk_pos_errs = []
    fk_rot_errs = []
    jac_errs = []
    grav_errs = []
    rne_errs = []

    canon_chains = {}
    for item in matlab_cases:
        q = np.asarray(item["q"], dtype=np.float64)
        dq = np.asarray(item["dq"], dtype=np.float64)
        ddq = np.asarray(item["ddq"], dtype=np.float64)
        t_ref = np.asarray(item["T_tool0"], dtype=np.float64).reshape(4, 4)
        j_ref = np.asarray(item["J_tool0"], dtype=np.float64).reshape(6, 6)
        g_ref = np.asarray(item["tau_grav"], dtype=np.float64)
        r_ref = np.asarray(item["tau_rne"], dtype=np.float64)

        t_dict = model.forward_kinematics(q)
        t_py = t_dict["tool0"]
        j_py = model.geometric_jacobian(q, target="tool0")
        g_py = model.gravity_torque(q)
        r_py = model.inverse_dynamics(q, dq, ddq)

        fk_pos_errs.append(float(np.linalg.norm(t_py[:3, 3] - t_ref[:3, 3])))
        fk_rot_errs.append(rot_err_rad(t_py[:3, :3], t_ref[:3, :3]))
        jac_errs.append(float(np.max(np.abs(j_py - j_ref))))
        grav_errs.append(float(np.max(np.abs(g_py - g_ref))))
        rne_errs.append(float(np.max(np.abs(r_py - r_ref))))

        if item["Name"] in {"Home", "Pick", "Place", "FoldedTransfer"}:
            chain_pts = [
                t_dict[ln][:3, 3]
                for ln in ("Base", "Turret", "UpperArm", "Forearm", "WristRoll", "WristPitch", "ToolCarrier", "tool0")
            ]
            canon_chains[item["Name"]] = np.asarray(chain_pts)

    py_summary = {
        "NumCases": len(matlab_cases),
        "MaxFkPosErrM": max(fk_pos_errs),
        "MaxFkRotErrRad": max(fk_rot_errs),
        "MaxJacobianErr": max(jac_errs),
        "MaxGravityTorqueErrNm": max(grav_errs),
        "MaxRneTorqueErrNm": max(rne_errs),
        "PassedAllGates": (
            max(fk_pos_errs) < 1e-6
            and max(fk_rot_errs) < 1e-6
            and max(jac_errs) < 1e-6
            and max(grav_errs) < 1e-4
            and max(rne_errs) < 1e-4
        ),
    }
    if not py_summary["PassedAllGates"]:
        raise RuntimeError(f"Python URDF parity failed: {py_summary}")

    report = {
        "UrdfPath": "urdf/SixAxisArm.urdf",
        "TestSuite": "4 canonical poses + 50 randomized valid 6-DOF states",
        "Thresholds": {
            "FkPosErrM": 1e-6,
            "FkRotErrRad": 1e-6,
            "JacobianErr": 1e-6,
            "GravityTorqueErrNm": 1e-4,
            "RneTorqueErrNm": 1e-4,
        },
        "MATLAB_importrobot_vs_CAD_Ref": matlab_urdf,
        "Python_URDF_RNE_vs_MATLAB_Ref": py_summary,
    }
    out_json = OUTPUT / "c1_parity_report.json"
    out_json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    # Plot 1x2 figure: 3D multi-pose URDF kinematic chains + Dual-Engine Parity Error Bars
    plt.rcParams.update({"font.size": 9.2, "axes.titlesize": 10.6})
    fig = plt.figure(figsize=(15.0, 5.8), dpi=220)

    ax3d = fig.add_subplot(1, 2, 1, projection="3d")
    styles = {
        "Home": ("#64748b", "--", "o"),
        "Pick": ("#2563eb", "-", "s"),
        "Place": ("#16a34a", "-", "^"),
        "FoldedTransfer": ("#ea580c", "-.", "D"),
    }
    for cname, pts in canon_chains.items():
        col, ls, mk = styles[cname]
        ax3d.plot(pts[:, 0] * 1000.0, pts[:, 1] * 1000.0, pts[:, 2] * 1000.0, ls=ls, color=col, lw=2.2, label=cname)
        ax3d.scatter(pts[:, 0] * 1000.0, pts[:, 1] * 1000.0, pts[:, 2] * 1000.0, color=col, marker=mk, s=34)
        ax3d.scatter([pts[-1, 0] * 1000.0], [pts[-1, 1] * 1000.0], [pts[-1, 2] * 1000.0], color=col, s=80, edgecolor="k")

    # Table reference surface grid (Z = 0)
    gx, gy = np.meshgrid(np.linspace(-50, 380, 5), np.linspace(-220, 260, 5))
    ax3d.plot_surface(gx, gy, np.zeros_like(gx), alpha=0.12, color="#94a3b8")
    ax3d.set_xlabel("X (mm)")
    ax3d.set_ylabel("Y (mm)")
    ax3d.set_zlabel("Z (mm)")
    ax3d.set_xlim(-60, 360)
    ax3d.set_ylim(-180, 220)
    ax3d.set_zlim(0, 460)
    ax3d.view_init(elev=22, azim=-48)
    ax3d.set_title("A. SixAxisArm.urdf Multi-Pose Kinematic Chain (tool0 TCP)", fontweight="bold", pad=10)
    ax3d.legend(loc="upper left", fontsize=8.3, framealpha=0.92)

    ax_err = fig.add_subplot(1, 2, 2)
    metrics = [
        "FK Position\nErr (m)",
        "FK Rotation\nErr (rad)",
        "Geometric\nJacobian Err",
        "Gravity FF\nTorque (N·m)",
        "Full RNE\nDynamics (N·m)",
    ]
    m_vals = [
        max(matlab_urdf["MaxFkPosErrM"], 1e-16),
        max(matlab_urdf["MaxFkRotErrRad"], 1e-16),
        max(matlab_urdf["MaxJacobianErr"], 1e-16),
        max(matlab_urdf["MaxGravityTorqueErrNm"], 1e-16),
        max(matlab_urdf["MaxRneTorqueErrNm"], 1e-16),
    ]
    p_vals = [
        max(py_summary["MaxFkPosErrM"], 1e-16),
        max(py_summary["MaxFkRotErrRad"], 1e-16),
        max(py_summary["MaxJacobianErr"], 1e-16),
        max(py_summary["MaxGravityTorqueErrNm"], 1e-16),
        max(py_summary["MaxRneTorqueErrNm"], 1e-16),
    ]
    x = np.arange(len(metrics))
    w = 0.36
    b1 = ax_err.bar(x - w / 2, m_vals, w, color="#2563eb", label="MATLAB importrobot(URDF) vs Simscape Ref")
    b2 = ax_err.bar(x + w / 2, p_vals, w, color="#0d9488", label="Python SixAxisURDFModel vs MATLAB Ref")
    ax_err.axhline(1e-6, color="#dc2626", linestyle="--", lw=1.3, label="Kinematic Tolerance (1e-6)")
    ax_err.axhline(1e-4, color="#d97706", linestyle=":", lw=1.5, label="Dynamics Torque Tolerance (1e-4 N·m)")
    ax_err.set_yscale("log")
    ax_err.set_ylim(1e-17, 1e-2)
    ax_err.set_xticks(x)
    ax_err.set_xticklabels(metrics, fontsize=8.5)
    ax_err.set_ylabel("Max Abs Error Across 54 Poses (log scale)")
    ax_err.set_title("B. Dual-Engine URDF Parity Residuals (54 Poses)", fontweight="bold", pad=10)
    ax_err.grid(axis="y", which="both", alpha=0.25, linestyle=":")
    ax_err.legend(loc="upper left", fontsize=8.0, framealpha=0.94)

    for bar, v in list(zip(b1, m_vals)) + list(zip(b2, p_vals)):
        ax_err.text(
            bar.get_x() + bar.get_width() / 2, v * 2.2, f"{v:.1e}",
            ha="center", va="bottom", fontsize=7.0, rotation=35, color="#0f172a", fontweight="bold",
        )

    fig.suptitle("Milestone C1: Standard SixAxisArm.urdf Export & Dual-Engine Parity Verification", fontsize=12.4, fontweight="bold")
    fig.tight_layout()
    out_png = OUTPUT / "c1-urdf-parity-and-kinematics.png"
    fig.savefig(out_png, dpi=220, bbox_inches="tight")
    plt.close(fig)
    print(f"[C1 Python] Parity PASSED ({len(matlab_cases)} poses): "
          f"FKpos={py_summary['MaxFkPosErrM']:.2e} m, Grav={py_summary['MaxGravityTorqueErrNm']:.2e} Nm, "
          f"RNE={py_summary['MaxRneTorqueErrNm']:.2e} Nm -> {out_png}")


if __name__ == "__main__":
    main()
