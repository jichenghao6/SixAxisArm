"""Milestone C2: General 6-DOF DLS IK (with singularity protection) & B-Stage SOE-Gated Planner."""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

import numpy as np

from kinematics_dynamics import SixAxisURDFModel, rot_axis


ROOT = Path(__file__).resolve().parents[1]
STAGES = ROOT.parent
URDF_PATH = ROOT / "urdf" / "SixAxisArm.urdf"
OUTPUT = ROOT / "output"
OUTPUT.mkdir(parents=True, exist_ok=True)


def rot_error_vec(r_des: np.ndarray, r_cur: np.ndarray) -> np.ndarray:
    """Exact SO(3) orientation error vector (angle * axis) in World frame."""
    r_err = r_des @ r_cur.T
    tr = max(-1.0, min(1.0, 0.5 * (float(np.trace(r_err)) - 1.0)))
    theta = math.acos(tr)
    skew = np.array(
        [
            r_err[2, 1] - r_err[1, 2],
            r_err[0, 2] - r_err[2, 0],
            r_err[1, 0] - r_err[0, 1],
        ],
        dtype=np.float64,
    )
    if theta < 1e-7:
        return 0.5 * skew
    s = math.sin(theta)
    if abs(s) > 1e-6:
        return (theta / (2.0 * s)) * skew
    # Near theta = pi: extract dominant eigenvector of (r_err + I)
    eigvals, eigvecs = np.linalg.eigh(0.5 * (r_err + r_err.T))
    axis = eigvecs[:, int(np.argmax(eigvals))]
    return theta * axis


def solve_ik_single(
    model: SixAxisURDFModel,
    t_des: np.ndarray,
    q_init: np.ndarray,
    pos_tol: float = 1e-4,
    rot_tol: float = 1e-3,
    max_iter: int = 120,
    sigma_thresh: float = 0.035,
    lam_min: float = 1e-4,
    lam_max: float = 0.12,
    enforce_simscape_j5: bool = True,
) -> dict:
    """Single-seed Damped Least-Squares IK with SVD adaptive singularity protection & line search."""
    q_lo = model.q_min + 0.012
    q_hi = model.q_max - 0.012
    if enforce_simscape_j5:
        q_hi[4] = min(q_hi[4], math.radians(98.0))  # Keep safely inside +100 deg Simscape hard stop

    q = np.clip(np.asarray(q_init, dtype=np.float64).copy(), q_lo, q_hi)
    p_des = t_des[:3, 3]
    r_des = t_des[:3, :3]

    min_sigma_seen = float("inf")
    it_used = 0
    stall_count = 0
    best_cost = float("inf")
    for it in range(1, max_iter + 1):
        it_used = it
        t_cur = model.forward_kinematics(q)["tool0"]
        e_p = p_des - t_cur[:3, 3]
        e_o = rot_error_vec(r_des, t_cur[:3, :3])
        pos_err = float(np.linalg.norm(e_p))
        rot_err = float(np.linalg.norm(e_o))
        if pos_err <= pos_tol and rot_err <= rot_tol:
            j = model.geometric_jacobian(q, target="tool0")
            s = np.linalg.svd(j, compute_uv=False)
            return {
                "converged": True,
                "q": q,
                "pos_err_m": pos_err,
                "rot_err_rad": rot_err,
                "sigma_min": float(s[-1]),
                "manipulability": float(np.prod(s)),
                "iterations": it - 1,
            }

        j = model.geometric_jacobian(q, target="tool0")
        s = np.linalg.svd(j, compute_uv=False)
        sig_min = float(s[-1])
        min_sigma_seen = min(min_sigma_seen, sig_min)
        # Adaptive LM damping: strong protection far from target or deep inside singularity, gentle near sub-mm convergence
        err_scale = min(1.0, max(0.08, (pos_err / 0.005 + rot_err / 0.05) * 0.5))
        if sig_min < sigma_thresh:
            lam = math.sqrt(lam_min**2 + (lam_max * err_scale * (1.0 - sig_min / sigma_thresh)) ** 2)
        else:
            lam = lam_min * (0.25 + 0.75 * err_scale)

        # Task-weighted error vector [e_o; 2.5 * e_p]
        w_task = np.array([1.0, 1.0, 1.0, 2.5, 2.5, 2.5], dtype=np.float64)
        jw = j * w_task[:, None]
        err_w = np.concatenate([e_o, e_p]) * w_task
        dq = jw.T @ np.linalg.solve(jw @ jw.T + (lam**2) * np.eye(6), err_w)

        max_step = float(np.max(np.abs(dq)))
        if max_step > 0.35:
            dq *= 0.35 / max_step

        # Backtracking line search on weighted residual
        cur_cost = pos_err**2 + (0.25 * rot_err) ** 2
        if cur_cost < best_cost * 0.995:
            best_cost = cur_cost
            stall_count = 0
        else:
            stall_count += 1
            if stall_count >= 12 and cur_cost > (5.0 * pos_tol) ** 2:
                break

        alpha = 1.0
        accepted = False
        while alpha >= 0.0625:
            q_try = np.clip(q + alpha * dq, q_lo, q_hi)
            t_try = model.forward_kinematics(q_try)["tool0"]
            pe = float(np.linalg.norm(p_des - t_try[:3, 3]))
            re = float(np.linalg.norm(rot_error_vec(r_des, t_try[:3, :3])))
            if pe**2 + (0.25 * re) ** 2 < cur_cost:
                q = q_try
                accepted = True
                break
            alpha *= 0.5
        if not accepted:
            q = np.clip(q + 0.1 * dq, q_lo, q_hi)

    t_cur = model.forward_kinematics(q)["tool0"]
    j = model.geometric_jacobian(q, target="tool0")
    s = np.linalg.svd(j, compute_uv=False)
    pos_err = float(np.linalg.norm(p_des - t_cur[:3, 3]))
    rot_err = float(np.linalg.norm(rot_error_vec(r_des, t_cur[:3, :3])))
    return {
        "converged": (pos_err <= pos_tol and rot_err <= rot_tol),
        "q": q,
        "pos_err_m": pos_err,
        "rot_err_rad": rot_err,
        "sigma_min": float(s[-1]),
        "manipulability": float(np.prod(s)),
        "iterations": it_used,
    }


def wrap_to_pi(ang: float) -> float:
    return (ang + math.pi) % math.tau - math.pi


def solve_ik_dls(
    model: SixAxisURDFModel,
    t_des: np.ndarray,
    q_seed: np.ndarray | None = None,
    enforce_simscape_j5: bool = True,
) -> dict:
    """Multi-start general 6-DOF DLS IK solver with analytical azimuth + yaw seed heuristic."""
    p = t_des[:3, 3]
    r_xy = max(float(math.hypot(p[0], p[1])), 0.10)
    phi_y = math.asin(min(0.92, 0.092 / r_xy))
    q1_az = wrap_to_pi(math.atan2(float(p[1]), float(p[0])) - phi_y)
    # Approximate tool yaw when J4~0 and wrist points down
    yaw_approx = math.atan2(float(t_des[1, 1]), float(t_des[0, 1])) - math.pi / 2.0
    q6_approx = wrap_to_pi(q1_az - yaw_approx)

    candidate_seeds: list[np.ndarray] = []
    if q_seed is not None:
        candidate_seeds.append(np.asarray(q_seed, dtype=np.float64))
    candidate_seeds.extend(
        [
            np.array([q1_az, 0.38, 0.25, 0.0, 0.94, q6_approx], dtype=np.float64),
            np.array([q1_az, 0.65, -0.35, 0.0, 1.25, q6_approx], dtype=np.float64),
            np.array([q1_az, 0.15, 0.65, 0.0, 0.77, q6_approx], dtype=np.float64),
            np.array([q1_az, -0.25, 0.85, 0.2, -0.80, -q6_approx], dtype=np.float64),
            np.array([q1_az, 0.45, -0.85, math.pi * 0.5, 0.95, wrap_to_pi(q6_approx + math.pi)], dtype=np.float64),
            np.array([wrap_to_pi(q1_az + math.pi), -0.45, -0.55, 0.0, -0.75, q6_approx], dtype=np.float64),
            np.array([0.0, 0.30, 0.20, 0.0, 0.90, 0.0], dtype=np.float64),
            np.array([q1_az + math.pi * 0.5, 0.20, -0.60, -1.2, 0.70, 0.5], dtype=np.float64),
            np.array([q1_az - math.pi * 0.5, 0.25, 0.50, 1.2, -0.70, -0.5], dtype=np.float64),
        ]
    )

    best = None
    for idx, s in enumerate(candidate_seeds):
        res = solve_ik_single(model, t_des, s, enforce_simscape_j5=enforce_simscape_j5)
        if res["converged"]:
            res["seed_used"] = idx
            return res
        if best is None or (res["pos_err_m"] + 0.1 * res["rot_err_rad"]) < (best["pos_err_m"] + 0.1 * best["rot_err_rad"]):
            best = res
            best["seed_used"] = idx

    # Deterministic multi-branch random restarts for general non-top-down 6-DOF poses
    rng_rs = np.random.default_rng(12345)
    q_lo = model.q_min + 0.05
    q_hi = model.q_max - 0.05
    if enforce_simscape_j5:
        q_hi[4] = min(q_hi[4], math.radians(97.0))
    n_restarts = 12 if q_seed is None else 6
    for rs_idx in range(n_restarts):
        s_rand = rng_rs.uniform(q_lo, q_hi)
        res = solve_ik_single(model, t_des, s_rand, max_iter=150, enforce_simscape_j5=enforce_simscape_j5)
        if res["converged"]:
            res["seed_used"] = len(candidate_seeds) + rs_idx
            return res
        if (res["pos_err_m"] + 0.1 * res["rot_err_rad"]) < (best["pos_err_m"] + 0.1 * best["rot_err_rad"]):
            best = res
            best["seed_used"] = len(candidate_seeds) + rs_idx
    return best  # type: ignore[return-value]


def run_ik_benchmark(model: SixAxisURDFModel) -> dict:
    """Benchmark DLS IK across 100 random reachable 6-DOF poses under BOTH WarmStart and true ColdStart."""
    rng = np.random.default_rng(20261128)
    q_lo = 0.85 * model.q_min
    q_hi = 0.85 * model.q_max

    poses: list[tuple[np.ndarray, np.ndarray, np.ndarray]] = []
    for _ in range(100):
        q_gt = rng.uniform(q_lo, q_hi)
        t_des = model.forward_kinematics(q_gt)["tool0"]
        q_pert = np.clip(q_gt + rng.uniform(-0.45, 0.45, size=6), model.q_min + 0.05, model.q_max - 0.05)
        poses.append((q_gt, t_des, q_pert))

    def eval_mode(use_warm_seed: bool):
        samples = []
        times_ms = []
        conv_count = 0
        for i, (_q_gt, t_des, q_pert) in enumerate(poses):
            t0 = time.perf_counter()
            if use_warm_seed:
                res = solve_ik_dls(model, t_des, q_seed=q_pert, enforce_simscape_j5=False)
                if not res["converged"]:
                    res = solve_ik_dls(model, t_des, q_seed=np.zeros(6), enforce_simscape_j5=False)
            else:
                res = solve_ik_dls(model, t_des, q_seed=None, enforce_simscape_j5=False)
            dt_ms = (time.perf_counter() - t0) * 1000.0
            times_ms.append(dt_ms)
            if res["converged"]:
                conv_count += 1
            samples.append(
                {
                    "id": i,
                    "converged": bool(res["converged"]),
                    "pos_err_mm": round(res["pos_err_m"] * 1000.0, 5),
                    "rot_err_mrad": round(res["rot_err_rad"] * 1000.0, 4),
                    "sigma_min": round(res["sigma_min"], 5),
                    "solve_ms": round(dt_ms, 2),
                    "iterations": int(res["iterations"]),
                }
            )
        return samples, {
            "NumRandomPoses": 100,
            "ConvergedCount": conv_count,
            "ConvergenceRatePct": round(100.0 * conv_count / 100.0, 2),
            "MeanSolveMs": round(float(np.mean(times_ms)), 2),
            "P95SolveMs": round(float(np.percentile(times_ms, 95.0)), 2),
            "MaxConvergedPosErrMm": max(s["pos_err_mm"] for s in samples if s["converged"]),
            "MaxConvergedRotErrMrad": max(s["rot_err_mrad"] for s in samples if s["converged"]),
        }

    warm_samples, warm_stats = eval_mode(True)
    cold_samples, cold_stats = eval_mode(False)

    # Near-singular wrist test (J5 = 0.005 rad -> J4 & J6 nearly collinear)
    q_sing = np.array([0.25, 0.40, 0.30, 0.15, 0.005, -0.35], dtype=np.float64)
    t_sing = model.forward_kinematics(q_sing)["tool0"]
    # Perturb desired pose slightly across singularity and verify DLS step stays bounded
    t_sing_step = t_sing.copy()
    t_sing_step[:3, 3] += np.array([0.005, -0.004, 0.003])
    res_sing = solve_ik_single(model, t_sing_step, q_sing, enforce_simscape_j5=False)
    sing_step_norm = float(np.linalg.norm(res_sing["q"] - q_sing))

    return {
        **warm_stats,
        "ColdStartBenchmark": cold_stats,
        "ColdStartSamples": cold_samples,
        "SingularityStressTest": {
            "TestQ5Rad": 0.005,
            "SigmaMinAtSingularity": round(float(np.linalg.svd(model.geometric_jacobian(q_sing), compute_uv=False)[-1]), 6),
            "DlsStepFinite": bool(np.all(np.isfinite(res_sing["q"]))),
            "JointStepNormRad": round(sing_step_norm, 4),
            "ResultPosErrMm": round(res_sing["pos_err_m"] * 1000.0, 4),
        },
        "Samples": warm_samples,
    }


def smooth_step(x: np.ndarray | float) -> np.ndarray | float:
    return x**3 * (10.0 + x * (-15.0 + 6.0 * x))


def progress_win(t: np.ndarray, win: tuple[float, float]) -> np.ndarray:
    return np.clip((t - win[0]) / (win[1] - win[0]), 0.0, 1.0)


def tool_rot_yaw(yaw_rad: float) -> np.ndarray:
    """Top-down tool rotation matrix matching ToolRotation=[0 0 1;0 1 0;-1 0 0] at yaw=0."""
    r_down = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]], dtype=np.float64)
    return rot_axis(np.array([0.0, 0.0, 1.0]), yaw_rad) @ r_down


def pose_t(pos_xyz: np.ndarray, rot_3x3: np.ndarray) -> np.ndarray:
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = rot_3x3
    t[:3, 3] = pos_xyz
    return t


class SoeUniversalPlanner:
    """Universal 6-DOF pick-and-place trajectory planner gated by Phase 1 B1+B2+B3 SOE & URDF hardware limits."""

    def __init__(self, model: SixAxisURDFModel, model_track_b: SixAxisURDFModel | None = None) -> None:
        self.model = model
        track_b_urdf = ROOT / "urdf" / "SixAxisArm_TrackB_40to1.urdf"
        self.model_track_b = model_track_b or (SixAxisURDFModel(track_b_urdf) if track_b_urdf.exists() else model)
        soe_file = STAGES / "SixAxisArm-Robustness" / "output" / "b3_safety_operating_envelope.json"
        b2_file = STAGES / "SixAxisArm-Robustness" / "output" / "b2_structural_fea.json"
        self.soe = json.loads(soe_file.read_text(encoding="utf-8"))["OperatingEnvelope"]
        b2 = json.loads(b2_file.read_text(encoding="utf-8"))
        # Linear elastic tip droop slope [mm/kg at 355 mm] from B2 for real-hardware Z compensation reference
        comp = b2["FullArmComplianceAndFrequency"]
        self.droop_slope_mm_per_kg = comp["Payload_200g"]["IncrementalPayloadSagMm"] / 0.200

    def evaluate_soe_gate(
        self,
        pick_xy: tuple[float, float],
        place_xy: tuple[float, float],
        mass_g: float,
        track: str,
        allow_polar_detour: bool = False,
    ) -> tuple[bool, list[str]]:
        """Pre-planning SOE validation across payload, workcell keepout, chord keepout, and Track A/B limits."""
        reasons = []
        if mass_g < 80.0:
            reasons.append(f"Payload {mass_g:.0f} g < 80 g (below 0.65 N table-contact confirmation gate >=67 g)")
        if mass_g > 200.0:
            reasons.append(f"Payload {mass_g:.0f} g > 200 g structural/brake-drop rating")

        for label, xy in (("Pick", pick_xy), ("Place", place_xy)):
            r_mm = math.hypot(xy[0], xy[1]) * 1000.0
            if r_mm < 155.0:
                reasons.append(f"{label} radius {r_mm:.1f} mm < 155 mm base keepout")
            if r_mm > 340.0:
                reasons.append(f"{label} radius {r_mm:.1f} mm > 340 mm continuous table boundary")
            if not (-0.12 <= xy[0] <= 0.45 and -0.18 <= xy[1] <= 0.34):
                reasons.append(f"{label} XY={xy} outside worktable [-0.12..0.45, -0.18..0.34] m")
            if track == "TrackA_20to1" and r_mm > 300.0:
                reasons.append(
                    f"{label} radius {r_mm:.1f} mm exceeds Track A (20:1) shaped-cycle thermal gate (<=300 mm transient / <=245 mm steady)"
                )

        if track != "TrackA_20to1" and not allow_polar_detour:
            us = np.linspace(0.0, 1.0, 101)
            pts = np.outer(1.0 - us, pick_xy) + np.outer(us, place_xy)
            min_chord_mm = float(np.min(np.hypot(pts[:, 0], pts[:, 1])) * 1000.0)
            if min_chord_mm < 155.0:
                reasons.append(
                    f"Direct XY chord enters base keepout cylinder (min r={min_chord_mm:.1f} mm < 155.0 mm); enable AllowPolarDetour"
                )

        return (len(reasons) == 0), reasons

    def plan_task(self, spec: dict) -> dict:
        """Validate SOE gate, solve 6-DOF DLS IK waypoints, generate smooth quintic C2 trajectory & RNE FF."""
        name = spec["Name"]
        pick_xy = tuple(float(v) for v in spec["PickXY"])
        place_xy = tuple(float(v) for v in spec["PlaceXY"])
        yaw_pick_deg = float(spec.get("YawPickDeg", 0.0))
        yaw_place_deg = float(spec.get("YawPlaceDeg", 0.0))
        mass_g = float(spec["MassG"])
        track = spec["Track"]
        allow_polar_detour = bool(spec.get("AllowPolarDetour", False))
        track_model = self.model if track == "TrackA_20to1" else self.model_track_b

        gate_ok, gate_reasons = self.evaluate_soe_gate(pick_xy, place_xy, mass_g, track, allow_polar_detour)
        r_pick_mm = round(math.hypot(*pick_xy) * 1000.0, 1)
        r_place_mm = round(math.hypot(*place_xy) * 1000.0, 1)
        if not gate_ok:
            return {
                "Name": name,
                "Track": track,
                "MassG": mass_g,
                "PickXY": list(pick_xy),
                "PlaceXY": list(place_xy),
                "ReachPickMm": r_pick_mm,
                "ReachPlaceMm": r_place_mm,
                "GatePassed": False,
                "GateReasons": gate_reasons,
            }

        grasp_z = 0.031
        approach_z = 0.090
        transit_z = 0.145
        dt = 0.01
        r_pick = tool_rot_yaw(math.radians(yaw_pick_deg))
        r_place = tool_rot_yaw(math.radians(yaw_place_deg))

        q_home = np.zeros(6, dtype=np.float64)
        res_pa = solve_ik_dls(self.model, pose_t(np.array([pick_xy[0], pick_xy[1], approach_z]), r_pick))
        res_pg = solve_ik_dls(self.model, pose_t(np.array([pick_xy[0], pick_xy[1], grasp_z]), r_pick), q_seed=res_pa["q"])
        # Solve PlaceApproach seeded smoothly via J1/J6 delta from PickApproach
        seed_pl = res_pa["q"].copy()
        phi_p = math.asin(min(0.9, 0.092 / max(math.hypot(*place_xy), 0.10)))
        seed_pl[0] = wrap_to_pi(math.atan2(place_xy[1], place_xy[0]) - phi_p)
        seed_pl[5] = wrap_to_pi(seed_pl[0] - math.radians(yaw_place_deg))
        res_la = solve_ik_dls(self.model, pose_t(np.array([place_xy[0], place_xy[1], approach_z]), r_place), q_seed=seed_pl)
        res_lg = solve_ik_dls(self.model, pose_t(np.array([place_xy[0], place_xy[1], grasp_z]), r_place), q_seed=res_la["q"])

        for lbl, rr in (("PickApproach", res_pa), ("PickGrasp", res_pg), ("PlaceApproach", res_la), ("PlaceGrasp", res_lg)):
            if not rr["converged"]:
                return {
                    "Name": name, "Track": track, "MassG": mass_g,
                    "GatePassed": False,
                    "GateReasons": [f"IK failed to converge at {lbl} (pos_err={rr['pos_err_m']*1000:.2f} mm)"],
                }

        q_pa, q_pg = res_pa["q"], res_pg["q"]
        q_la, q_lg = res_la["q"], res_lg["q"]
        min_sigma = min(res_pa["sigma_min"], res_pg["sigma_min"], res_la["sigma_min"], res_lg["sigma_min"])

        # Schedule smooth phases cleanly matching Simscape contact dwell requirements
        if track == "TrackA_20to1":
            # Radial-folded B1 strategy keeping transit J2 RMS <= 0.180 N·m
            q_fold_pick = np.array([q_pa[0], 0.05, -0.15, 0.0, math.pi / 2.0 - 0.05 + 0.15, q_pa[5]])
            q_fold_place = np.array([q_la[0], 0.05, -0.15, 0.0, math.pi / 2.0 - 0.05 + 0.15, q_la[5]])
            t_stop = 10.20
            close_win = (1.98, 2.33)
            lift_win = (2.55, 4.25)
            trans_win = (4.10, 5.65)
            rel_win = (7.25, 7.65)
        else:
            # Track B (40:1): fast direct Cartesian high-arc transit with simultaneous continuous yaw rotation
            t_stop = 9.20
            close_win = (1.65, 2.05)
            lift_win = (2.30, 3.60)
            trans_win = (3.40, 5.20)
            rel_win = (6.65, 7.05)

        t_vec = np.round(np.arange(0.0, t_stop + 1e-9, dt), 4)
        n = len(t_vec)
        q_traj = np.zeros((n, 6), dtype=np.float64)
        pad_pos = np.zeros((n, 3), dtype=np.float64)

        us_chk = np.linspace(0.0, 1.0, 101)
        pts_chk = np.outer(1.0 - us_chk, pick_xy) + np.outer(us_chk, place_xy)
        use_polar_arc = allow_polar_detour and (float(np.min(np.hypot(pts_chk[:, 0], pts_chk[:, 1]))) < 0.160)
        r_pick_m = math.hypot(*pick_xy)
        r_place_m = math.hypot(*place_xy)
        th_pick = math.atan2(pick_xy[1], pick_xy[0])
        th_place = th_pick + wrap_to_pi(math.atan2(place_xy[1], place_xy[0]) - th_pick)

        failed_ik_samples = 0
        def checked_ik(t_target: np.ndarray, seed: np.ndarray) -> np.ndarray:
            nonlocal failed_ik_samples
            rr = solve_ik_dls(self.model, t_target, q_seed=seed)
            if not rr["converged"] and rr["pos_err_m"] > 1e-3:
                failed_ik_samples += 1
            elif rr["rot_err_rad"] > 5e-3:
                failed_ik_samples += 1
            return rr["q"]

        q_prev_desc = q_pa
        q_prev_pl = q_la
        for i, t in enumerate(t_vec):
            if track == "TrackA_20to1":
                if t <= 1.35:
                    u = smooth_step(t / 1.35)
                    qk = q_home + u * (q_pa - q_home)
                elif t <= 1.95:
                    u = smooth_step((t - 1.35) / 0.60)
                    p_t = np.array([pick_xy[0], pick_xy[1], approach_z + u * (grasp_z - approach_z)])
                    qk = checked_ik(pose_t(p_t, r_pick), q_prev_desc)
                    q_prev_desc = qk
                elif t <= 2.55:
                    qk = q_pg
                elif t <= 3.10:
                    u = smooth_step((t - 2.55) / 0.55)
                    p_t = np.array([pick_xy[0], pick_xy[1], grasp_z + u * (approach_z - grasp_z)])
                    qk = checked_ik(pose_t(p_t, r_pick), q_prev_desc)
                    q_prev_desc = qk
                elif t <= 4.25:
                    u = smooth_step((t - 3.10) / 1.15)
                    qk = q_pa + u * (q_fold_pick - q_pa)
                elif t <= 5.45:
                    u = smooth_step((t - 4.25) / 1.20)
                    qk = q_fold_pick + u * (q_fold_place - q_fold_pick)
                elif t <= 6.60:
                    u = smooth_step((t - 5.45) / 1.15)
                    qk = q_fold_place + u * (q_la - q_fold_place)
                elif t <= 7.20:
                    u = smooth_step((t - 6.60) / 0.60)
                    p_t = np.array([place_xy[0], place_xy[1], approach_z + u * (grasp_z - approach_z)])
                    qk = checked_ik(pose_t(p_t, r_place), q_prev_pl)
                    q_prev_pl = qk
                elif t <= 7.85:
                    qk = q_lg
                elif t <= 8.45:
                    u = smooth_step((t - 7.85) / 0.60)
                    p_t = np.array([place_xy[0], place_xy[1], grasp_z + u * (approach_z - grasp_z)])
                    qk = checked_ik(pose_t(p_t, r_place), q_prev_pl)
                    q_prev_pl = qk
                elif t <= 9.85:
                    u = smooth_step((t - 8.45) / 1.40)
                    qk = q_la + u * (q_home - q_la)
                else:
                    qk = q_home
            else:
                # Track B: Cartesian approach -> vertical lift -> high-arch Cartesian/polar transit -> vertical place -> Home
                if t <= 1.20:
                    u = smooth_step(t / 1.20)
                    qk = q_home + u * (q_pa - q_home)
                elif t <= 1.62:
                    u = smooth_step((t - 1.20) / 0.42)
                    p_t = np.array([pick_xy[0], pick_xy[1], approach_z + u * (grasp_z - approach_z)])
                    qk = checked_ik(pose_t(p_t, r_pick), q_prev_desc)
                    q_prev_desc = qk
                elif t <= 2.30:
                    qk = q_pg
                elif t <= 3.00:
                    u = smooth_step((t - 2.30) / 0.70)
                    p_t = np.array([pick_xy[0], pick_xy[1], grasp_z + u * (transit_z - grasp_z)])
                    qk = checked_ik(pose_t(p_t, r_pick), q_prev_desc)
                    q_prev_desc = qk
                elif t <= 5.50:
                    u = smooth_step((t - 3.00) / 2.50)
                    if use_polar_arc:
                        r_t = (1.0 - u) * r_pick_m + u * r_place_m
                        r_t = max(r_t, 0.170)
                        th_t = th_pick + u * (th_place - th_pick)
                        xy_t = np.array([r_t * math.cos(th_t), r_t * math.sin(th_t)])
                    else:
                        xy_t = np.array(pick_xy) + u * (np.array(place_xy) - np.array(pick_xy))
                    # Slight upward arc peaking at +15 mm at mid-transfer
                    z_t = transit_z + 0.015 * math.sin(math.pi * u)
                    yaw_t = math.radians(yaw_pick_deg + u * (yaw_place_deg - yaw_pick_deg))
                    qk = checked_ik(pose_t(np.array([xy_t[0], xy_t[1], z_t]), tool_rot_yaw(yaw_t)), q_prev_desc)
                    q_prev_desc = qk
                elif t <= 6.20:
                    u = smooth_step((t - 5.50) / 0.70)
                    p_t = np.array([place_xy[0], place_xy[1], transit_z + u * (approach_z - transit_z)])
                    qk = checked_ik(pose_t(p_t, r_place), q_prev_desc)
                    q_prev_desc = qk
                elif t <= 6.62:
                    u = smooth_step((t - 6.20) / 0.42)
                    p_t = np.array([place_xy[0], place_xy[1], approach_z + u * (grasp_z - approach_z)])
                    qk = checked_ik(pose_t(p_t, r_place), q_prev_desc)
                    q_prev_desc = qk
                elif t <= 7.25:
                    qk = q_lg
                elif t <= 7.80:
                    u = smooth_step((t - 7.25) / 0.55)
                    p_t = np.array([place_xy[0], place_xy[1], grasp_z + u * (approach_z - grasp_z)])
                    qk = checked_ik(pose_t(p_t, r_place), q_prev_desc)
                    q_prev_desc = qk
                elif t <= 8.95:
                    u = smooth_step((t - 7.80) / 1.15)
                    qk = q_la + u * (q_home - q_la)
                else:
                    qk = q_home

            q_traj[i] = qk
            pad_pos[i] = track_model.forward_kinematics(qk)["tool0"][:3, 3]

        # Enforce full-trajectory IK, branch continuity, keepout cylinder, velocity & motor-limited torque gates
        if failed_ik_samples > 0:
            gate_ok = False
            gate_reasons.append(f"Intermediate waypoint IK failed at {failed_ik_samples} samples")

        max_step_rad = float(np.max(np.abs(np.diff(q_traj, axis=0))))
        if max_step_rad > 0.08:
            gate_ok = False
            gate_reasons.append(f"Branch continuity violated: max step {max_step_rad:.3f} rad > 0.08 rad")

        dq_traj = np.gradient(q_traj, t_vec, axis=0)
        ddq_traj = np.gradient(dq_traj, t_vec, axis=0)

        # Compute exact arm RNE feedforward (payload=0 matches create_arm_robot reference; payload RMS checked separately)
        ratio_j2 = 20.0 if track == "TrackA_20to1" else 40.0
        eta_j2 = 0.90 * 0.95  # gear * belt = 0.855
        tau_ff = np.zeros_like(q_traj)
        tau_loaded_all = np.zeros_like(q_traj)
        tau_j2_loaded = np.zeros(n, dtype=np.float64)
        carry_mask = (t_vec >= close_win[1]) & (t_vec <= rel_win[0])

        min_tcp_z = float(np.min(pad_pos[:, 2]))
        # Check radial keep-out after Home approach (from State 30 arrival at PickApproach onwards until retract-to-Home)
        active_xy_mask = (t_vec >= 1.35) & (t_vec <= (8.45 if track == "TrackA_20to1" else 7.80))
        tcp_r_active_mm = np.hypot(pad_pos[active_xy_mask, 0], pad_pos[active_xy_mask, 1]) * 1000.0
        min_tcp_r_mm = float(np.min(tcp_r_active_mm))
        max_tcp_r_mm = float(np.max(tcp_r_active_mm))
        if min_tcp_r_mm < 155.0:
            gate_ok = False
            gate_reasons.append(f"Workcell keepout violated mid-trajectory: min TCP radius {min_tcp_r_mm:.1f} mm < 155.0 mm")
        if max_tcp_r_mm > 355.0:
            gate_ok = False
            gate_reasons.append(f"Workspace envelope violated mid-trajectory: max TCP radius {max_tcp_r_mm:.1f} mm > 355.0 mm")
        if min_tcp_z * 1000.0 < 25.0:
            gate_ok = False
            gate_reasons.append(f"Table clearance violated: min TCP Z {min_tcp_z*1000.0:.2f} mm < 25.0 mm")

        for i in range(n):
            tau_ff[i] = track_model.inverse_dynamics(q_traj[i], dq_traj[i], ddq_traj[i], payload_kg=0.0)
            p_load = (mass_g / 1000.0) if carry_mask[i] else 0.0
            tau_loaded = track_model.inverse_dynamics(q_traj[i], dq_traj[i], ddq_traj[i], payload_kg=p_load)
            tau_loaded_all[i] = tau_loaded
            tau_j2_loaded[i] = abs(tau_loaded[1]) / (ratio_j2 * eta_j2)

        peak_dq = np.max(np.abs(dq_traj), axis=0)
        peak_tau = np.max(np.abs(tau_loaded_all), axis=0)
        for j_idx in range(6):
            if peak_dq[j_idx] > track_model.vel_limits[j_idx] + 1e-6:
                gate_ok = False
                gate_reasons.append(
                    f"J{j_idx+1} velocity {peak_dq[j_idx]:.3f} rad/s > URDF limit {track_model.vel_limits[j_idx]:.3f} rad/s"
                )
            if peak_tau[j_idx] > track_model.effort_limits[j_idx] + 1e-6:
                gate_ok = False
                gate_reasons.append(
                    f"J{j_idx+1} loaded torque {peak_tau[j_idx]:.3f} Nm > motor-limited URDF effort {track_model.effort_limits[j_idx]:.3f} Nm"
                )

        pred_j2_rms = float(math.sqrt(np.trapezoid(tau_j2_loaded**2, t_vec) / t_vec[-1]))
        # Track A gate check against thermal target
        if track == "TrackA_20to1" and pred_j2_rms > 0.185:
            gate_ok = False
            gate_reasons.append(f"Predicted Track A J2 RMS {pred_j2_rms:.4f} N·m > 0.185 N·m thermal gate")

        jaw_force = 7.0 * (smooth_step(progress_win(t_vec, close_win)) - smooth_step(progress_win(t_vec, rel_win)))
        z_droop_comp_mm = round(self.droop_slope_mm_per_kg * (mass_g / 1000.0) * (max(r_pick_mm, r_place_mm) / 355.0), 3)

        return {
            "Name": name,
            "Track": track,
            "RatioJ2": ratio_j2,
            "MassG": mass_g,
            "PickXY": list(pick_xy),
            "PlaceXY": list(place_xy),
            "YawPickDeg": yaw_pick_deg,
            "YawPlaceDeg": yaw_place_deg,
            "ReachPickMm": r_pick_mm,
            "ReachPlaceMm": r_place_mm,
            "PolarDetourUsed": use_polar_arc,
            "MinTcpRadiusMm": round(min_tcp_r_mm, 2),
            "MaxTcpRadiusMm": round(max_tcp_r_mm, 2),
            "PeakJointRatesRadS": [round(float(v), 4) for v in peak_dq],
            "PeakLoadedTorquesNm": [round(float(v), 4) for v in peak_tau],
            "GatePassed": gate_ok,
            "GateReasons": gate_reasons,
            "MinWaypointSigma": round(min_sigma, 4),
            "MaxJointStepRad": round(max_step_rad, 5),
            "MinTcpHeightMm": round(min_tcp_z * 1000.0, 2),
            "PredictedJ2MotorRmsNm": round(pred_j2_rms, 4),
            "B2DroopPreCompHardwareMm": z_droop_comp_mm,
            "StopTime": t_stop,
            "CloseWindow": list(close_win),
            "LiftWindow": list(lift_win),
            "TransferWindow": list(trans_win),
            "ReleaseWindow": list(rel_win),
            "Time": t_vec.tolist(),
            "Angles": np.round(q_traj, 7).tolist(),
            "PadPosition": np.round(pad_pos, 6).tolist(),
            "FeedforwardTorqueNm": np.round(tau_ff, 6).tolist(),
            "JawForce": np.round(jaw_force, 5).tolist(),
        }


def main() -> None:
    model = SixAxisURDFModel(URDF_PATH)

    print("[C2] Running 100-pose randomized 6-DOF DLS IK + singularity stress benchmark...")
    bench = run_ik_benchmark(model)
    (OUTPUT / "c2_ik_benchmark.json").write_text(json.dumps(bench, indent=2) + "\n", encoding="utf-8")
    print(
        f"     -> WarmStart: {bench['ConvergedCount']}/100 ({bench['ConvergenceRatePct']}%), Mean={bench['MeanSolveMs']} ms | "
        f"ColdStart: {bench['ColdStartBenchmark']['ConvergedCount']}/100 ({bench['ColdStartBenchmark']['ConvergenceRatePct']}%), "
        f"Mean={bench['ColdStartBenchmark']['MeanSolveMs']} ms | SingularityStep={bench['SingularityStressTest']['JointStepNormRad']} rad"
    )
    if bench["ConvergenceRatePct"] < 98.0 or bench["ColdStartBenchmark"]["ConvergenceRatePct"] < 98.0:
        raise RuntimeError(f"IK benchmark below 98%: warm={bench['ConvergenceRatePct']}%, cold={bench['ColdStartBenchmark']['ConvergenceRatePct']}%")

    planner = SoeUniversalPlanner(model)
    task_specs = [
        # 3 Negative SOE Gate Tests
        {"Name": "GateReject_50g_UnderTableMin", "PickXY": [0.230, 0.080], "PlaceXY": [0.210, 0.160], "YawPickDeg": 0.0, "YawPlaceDeg": 0.0, "MassG": 50, "Track": "TrackB_40to1"},
        {"Name": "GateReject_310mm_TrackA_Thermal", "PickXY": [0.295, 0.095], "PlaceXY": [0.220, 0.100], "YawPickDeg": 0.0, "YawPlaceDeg": 30.0, "MassG": 120, "Track": "TrackA_20to1"},
        {"Name": "GateReject_BaseKeepoutChord", "PickXY": [0.160, -0.140], "PlaceXY": [0.060, 0.160], "YawPickDeg": 0.0, "YawPlaceDeg": 45.0, "MassG": 120, "Track": "TrackB_40to1", "AllowPolarDetour": False},
        # 8 Valid Diverse Multi-Pose Simscape Verification Tasks
        {"Name": "T1_NominalRef_20to1_Folded", "PickXY": [0.250, 0.090], "PlaceXY": [0.232, 0.184], "YawPickDeg": 0.0, "YawPlaceDeg": 0.0, "MassG": 120, "Track": "TrackA_20to1"},
        {"Name": "T2_CrossQuad_Yaw45_20to1", "PickXY": [0.220, -0.070], "PlaceXY": [0.195, 0.125], "YawPickDeg": 0.0, "YawPlaceDeg": 45.0, "MassG": 120, "Track": "TrackA_20to1"},
        {"Name": "T3_ShortArc_YawNeg60_20to1", "PickXY": [0.190, 0.110], "PlaceXY": [0.225, -0.050], "YawPickDeg": 0.0, "YawPlaceDeg": -60.0, "MassG": 120, "Track": "TrackA_20to1"},
        {"Name": "T4_Heavy180g_Yaw30_40to1", "PickXY": [0.240, -0.040], "PlaceXY": [0.210, 0.160], "YawPickDeg": 0.0, "YawPlaceDeg": 30.0, "MassG": 180, "Track": "TrackB_40to1"},
        {"Name": "T5_WideReach295mm_Yaw90_40to1", "PickXY": [0.285, 0.075], "PlaceXY": [0.240, -0.095], "YawPickDeg": 0.0, "YawPlaceDeg": 90.0, "MassG": 120, "Track": "TrackB_40to1"},
        {"Name": "T6_FarReach310mm_200g_40to1", "PickXY": [0.295, 0.095], "PlaceXY": [0.275, -0.060], "YawPickDeg": 0.0, "YawPlaceDeg": -45.0, "MassG": 200, "Track": "TrackB_40to1"},
        {"Name": "T7_LongSwing82deg_Yaw60_40to1", "PickXY": [0.200, -0.115], "PlaceXY": [0.165, 0.215], "YawPickDeg": 0.0, "YawPlaceDeg": 60.0, "MassG": 120, "Track": "TrackB_40to1"},
        {"Name": "T8_DetourSafe_KeepoutArc_40to1", "PickXY": [0.160, -0.140], "PlaceXY": [0.060, 0.160], "YawPickDeg": 0.0, "YawPlaceDeg": 45.0, "MassG": 120, "Track": "TrackB_40to1", "AllowPolarDetour": True},
    ]

    rejected = []
    accepted = []
    for sp in task_specs:
        plan = planner.plan_task(sp)
        if plan["GatePassed"]:
            accepted.append(plan)
            print(
                f"  [PASS GATE] {plan['Name']:<32s} Track={plan['Track']:<12s} m={plan['MassG']:>3.0f}g "
                f"R=({plan['ReachPickMm']:.0f}->{plan['ReachPlaceMm']:.0f}mm, min={plan['MinTcpRadiusMm']:.0f}) PredJ2RMS={plan['PredictedJ2MotorRmsNm']:.4f}Nm"
            )
        else:
            rejected.append(plan)
            print(f"  [REJECTED ] {plan['Name']:<32s} Reasons={plan['GateReasons']}")

    assert len(rejected) == 3, f"Expected 3 gate rejections, got {len(rejected)}"
    assert len(accepted) == 8, f"Expected 8 accepted tasks, got {len(accepted)}"

    out_tasks = {"RejectedGateTests": rejected, "AcceptedTasks": accepted}
    (OUTPUT / "c2_planned_tasks.json").write_text(json.dumps(out_tasks) + "\n", encoding="utf-8")
    print(f"[C2] Wrote {OUTPUT / 'c2_planned_tasks.json'} (3 gate rejections + 8 full multi-pose Simscape tasks).")


if __name__ == "__main__":
    main()
