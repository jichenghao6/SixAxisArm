"""Milestone C3: Prepare SIL inputs, verify C++17 vs Python vs SystemSim parity & plot C3 figure."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from controller_core import SixAxisControllerCore


ROOT = Path(__file__).resolve().parents[1]
STAGES = ROOT.parent
OUTPUT = ROOT / "output"
OUTPUT.mkdir(parents=True, exist_ok=True)
URDF_PATH = ROOT / "urdf" / "SixAxisArm.urdf"

SIL_SCENARIOS = [
    "Nominal",
    "ControlledReset",
    "LoadedPowerLoss",
    "LoadedPowerLoss_OnlineRecovery",
    "MissedGrip_NonHomeReset",
    "EncoderFault_OnlineRecovery",
]


def eval_cmd_and_enc(scen: str, t: float) -> tuple[list[int], list[int]]:
    """Exact operator command schedule & encoder health from SixAxisArm-SystemSim/sim/run_system_tests.m."""
    cmd = [0, 0, 0, 0, 0]
    enc = [1, 1, 1, 1, 1, 1, 1]

    def set_from_schedule(times: list[float], rows: list[list[int]]) -> None:
        idx = 0
        for k, tk in enumerate(times):
            if t + 1e-9 >= tk:
                idx = k
        for j in range(5):
            cmd[j] = rows[idx][j]

    if scen in ("Nominal", "LoadedPowerLoss"):
        times = [0.0, 0.03, 0.05, 0.08, 0.22, 1.58, 1.74, 10.9]
        rows = [[0, 0, 0, 0, 0] for _ in times]
        rows[1][1] = 1
        rows[3][0] = 1
        rows[5][1] = 1
        set_from_schedule(times, rows)
        if scen == "LoadedPowerLoss":
            cmd[4] = 1
    elif scen == "ControlledReset":
        times = [0.0, 0.08, 0.22, 1.45, 1.52, 1.56, 1.60, 1.66, 1.72, 1.78, 1.86, 3.40, 3.54, 3.70, 3.86, 4.00]
        rows = [[0, 0, 0, 0, 0] for _ in times]
        for idx in (1, 11):
            rows[idx][0] = 1
        for idx in (5, 6, 7, 13):
            rows[idx][1] = 1
        rows[3][2] = 1
        for idx in (6, 9):
            rows[idx][3] = 1
        set_from_schedule(times, rows)
    elif scen == "LoadedPowerLoss_OnlineRecovery":
        times = [0, 0.03, 0.05, 0.08, 0.22, 1.58, 1.74, 6.10, 6.18, 6.35, 6.60, 6.68, 15.10, 15.20, 15.32, 15.60, 15.72, 16.20]
        rows = [[0, 0, 0, 0, 0] for _ in times]
        for idx in (3, 13):
            rows[idx][0] = 1
        for idx in (1, 5, 15):
            rows[idx][1] = 1
        for idx in (7, 10):
            rows[idx][3] = 1
        for idx in range(0, 9):
            rows[idx][4] = 1
        set_from_schedule(times, rows)
    elif scen == "MissedGrip_NonHomeReset":
        times = [0, 0.03, 0.05, 0.08, 0.22, 1.58, 1.74, 5.20, 5.30, 7.20, 7.32, 7.65, 7.77, 8.50]
        rows = [[0, 0, 0, 0, 0] for _ in times]
        for idx in (3, 9):
            rows[idx][0] = 1
        for idx in (1, 5, 11):
            rows[idx][1] = 1
        rows[7][3] = 1
        set_from_schedule(times, rows)
    elif scen == "EncoderFault_OnlineRecovery":
        times = [0, 0.03, 0.05, 0.08, 0.22, 1.58, 1.74, 3.00, 3.10, 3.60, 3.70, 5.75, 5.87, 6.20, 6.32, 7.20]
        rows = [[0, 0, 0, 0, 0] for _ in times]
        for idx in (3, 11):
            rows[idx][0] = 1
        for idx in (1, 5, 13):
            rows[idx][1] = 1
        for idx in (7, 9):
            rows[idx][3] = 1
        set_from_schedule(times, rows)
        if 2.60 - 1e-9 <= t < 3.40 - 1e-9:
            enc[4] = 0
    return cmd, enc


def prepare() -> None:
    # 1. Gravity test vectors (54 MATLAB reference poses from C1)
    ref_cases = json.loads((OUTPUT / "c1_matlab_reference_cases.json").read_text(encoding="utf-8"))["Cases"]
    with (OUTPUT / "c3_grav_test_vectors.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Name", "q1", "q2", "q3", "q4", "q5", "q6", "g1", "g2", "g3", "g4", "g5", "g6"])
        for c in ref_cases:
            w.writerow([c["Name"], *c["q"], *c["tau_grav"]])

    # 2. Extract task path + 5 SystemSim SIL scenario traces cleanly
    sys_csv = STAGES / "SixAxisArm-SystemSim" / "output" / "system_trace.csv"
    with sys_csv.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        by_scen: dict[str, list[dict]] = {s: [] for s in SIL_SCENARIOS}
        for row in reader:
            sc = row["Scenario"]
            if sc in by_scen:
                by_scen[sc].append(row)

    # Extract Nominal task path (State >= 30 and UsingTask) keyed by TaskClock_s
    task_pts: list[tuple[float, list[float]]] = []
    seen_t = set()
    for row in by_scen["Nominal"]:
        st = int(round(float(row["State"])))
        tc = float(row["TaskClock_s"])
        if 20 <= st <= 100:
            key = round(tc, 4)
            if key not in seen_t:
                seen_t.add(key)
                qs = [float(row[f"ArmQ{j}_rad"]) for j in range(1, 7)]
                task_pts.append((tc, qs))
    with (OUTPUT / "c3_task_path.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["TaskClock_s", "q1", "q2", "q3", "q4", "q5", "q6"])
        for tc, qs in task_pts:
            w.writerow([tc, *qs])

    # Write combined SIL input stream + reference truth file
    total_rows = 0
    with (OUTPUT / "c3_sil_inputs.csv").open("w", newline="", encoding="utf-8") as f_in, (
        OUTPUT / "c3_systemsim_truth.csv"
    ).open("w", newline="", encoding="utf-8") as f_tr:
        w_in = csv.writer(f_in)
        w_tr = csv.writer(f_tr)
        w_in.writerow(
            [
                "Scenario", "Time_s",
                "Cmd1", "Cmd2", "Cmd3", "Cmd4", "Cmd5",
                "Bus_V", "Jaw1N", "Jaw2N", "TableN",
                "ArmQ1", "ArmQ2", "ArmQ3", "ArmQ4", "ArmQ5", "ArmQ6",
                "Enc1", "Enc2", "Enc3", "Enc4", "Enc5", "Enc6", "Enc7",
            ]
        )
        w_tr.writerow(
            [
                "Scenario", "Time_s", "State", "FaultCode", "Homed", "CycleRejected",
                "ResetAccepted", "Brownout", "Undervoltage", "BrakeRelease", "ClearElectrical",
                "RefMode", "EnabledMask",
            ]
        )
        for sc in SIL_SCENARIOS:
            for row in by_scen[sc]:
                t = float(row["Time_s"])
                cmd, enc = eval_cmd_and_enc(sc, t)
                w_in.writerow(
                    [
                        sc, row["Time_s"], *cmd, row["Bus_V"], row["Jaw1N"], row["Jaw2N"], row["TableN"],
                        *[row[f"ArmQ{j}_rad"] for j in range(1, 7)], *enc,
                    ]
                )
                en_mask = sum((1 << (j - 1)) for j in range(1, 8) if int(round(float(row[f"Enabled{j}"]))) > 0)
                w_tr.writerow(
                    [
                        sc, row["Time_s"],
                        int(round(float(row["State"]))),
                        int(round(float(row["FaultCode"]))),
                        int(round(float(row["Homed"]))),
                        int(round(float(row["CycleRejected"]))),
                        int(round(float(row["ResetAccepted"]))),
                        int(round(float(row["Brownout"]))),
                        int(round(float(row["Undervoltage"]))),
                        int(round(float(row["BrakeRelease"]))),
                        int(round(float(row["ClearElectrical"]))),
                        int(round(float(row["RefMode"]))),
                        en_mask,
                    ]
                )
                total_rows += 1
    print(f"[C3 Prepare] Exported {len(ref_cases)} gravity vectors and {total_rows} SIL ticks across {len(SIL_SCENARIOS)} scenarios.")


def run_python_sil(home: np.ndarray, task_t: np.ndarray, task_q: np.ndarray) -> list[dict]:
    ctrl = SixAxisControllerCore(URDF_PATH)
    ctrl.configure(home, task_t, task_q)
    out = []
    cur_scen = None
    prev_q = np.zeros(6)
    with (OUTPUT / "c3_sil_inputs.csv").open("r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            sc = row["Scenario"]
            if sc != cur_scen:
                ctrl.reset()
                cur_scen = sc
                first = True
            else:
                first = False
            cmds = [int(row[f"Cmd{i}"]) != 0 for i in range(1, 6)]
            q = np.array([float(row[f"ArmQ{j}"]) for j in range(1, 7)], dtype=np.float64)
            dq = np.zeros(6) if first else (q - prev_q) / 0.002
            prev_q = q
            encs = [int(row[f"Enc{j}"]) != 0 for j in range(1, 8)]
            res = ctrl.step(
                cmds, q, dq,
                float(row["Jaw1N"]), float(row["Jaw2N"]), float(row["TableN"]),
                float(row["Bus_V"]), encs,
            )
            out.append(
                {
                    "Scenario": sc,
                    "Time_s": float(row["Time_s"]),
                    "State": int(res["sup"]["state"]),
                    "FaultCode": int(res["sup"]["fault"]),
                    "Homed": int(res["sup"]["homed"]),
                    "CycleRejected": int(res["sup"]["rejected_cycle"]),
                    "ResetAccepted": int(res["sup"]["reset_accepted"]),
                    "Brownout": int(res["prot"]["brownout"]),
                    "Undervoltage": int(res["prot"]["undervoltage"]),
                    "BrakeRelease": int(res["prot"]["brake_release"]),
                    "ClearElectrical": int(res["sup"]["clear_electrical"]),
                    "RefMode": int(res["sup"]["ref_mode"]),
                    "EnabledMask": int(res["enabled_mask"]),
                    "GravityFfJ2": float(res["gravity_ff_nm"][1]),
                    "QRefJ2": float(res["q_ref_rad"][1]),
                    "TauCmdJ2": float(res["tau_cmd_nm"][1]),
                    "GripCmdN": float(res["grip_cmd_n"]),
                }
            )
    return out


def run_python_closed_loop(home: np.ndarray, task_t: np.ndarray, task_q: np.ndarray, stop_s: float, inject_outage: bool) -> list[dict]:
    j_eff = np.array([0.06, 0.25, 0.08, 0.015, 0.015, 0.008], dtype=np.float64)
    b_vis = np.array([0.18, 0.45, 0.22, 0.04, 0.04, 0.02], dtype=np.float64)
    k_deg = math.pi / 180.0
    start_q = home + np.array([4.0, -4.0, 4.0, 2.0, -3.0, 4.0], dtype=np.float64) * k_deg
    q = (home if inject_outage else start_q).copy()
    dq = np.zeros(6, dtype=np.float64)
    q_latch = q.copy()
    brake_latched = False
    v_bus = 24.0
    prev_disc = False
    precharge = False
    pre_t = 0.0
    grip_n = 0.0
    part_lifted = False

    ctrl = SixAxisControllerCore(URDF_PATH)
    ctrl.configure(home, task_t, task_q)
    if not inject_outage:
        ctrl.set_home_start(start_q)

    rows = []
    steps = int(round(stop_s / 0.002))
    for k in range(steps + 1):
        t = k * 0.002
        cmds = [False] * 5
        if not inject_outage:
            cmds[0] = (0.08 <= t < 0.22)
            cmds[1] = (1.58 <= t < 1.74)
            cut_hook = False
        else:
            cmds[0] = (0.08 <= t < 0.22) or (15.20 <= t < 15.32)
            cmds[1] = (1.58 <= t < 1.74) or (15.60 <= t < 15.72)
            cmds[3] = (6.60 <= t < 6.68)
            cut_hook = (4.00 <= t < 6.35)

        res = ctrl.step(
            cmds, q, dq, grip_n, grip_n, 0.0 if part_lifted else 1.1772, v_bus, [True] * 7,
            inject_power_cut=cut_hook,
        )
        sup = res["sup"]
        prot = res["prot"]
        st = int(sup["state"])
        if 50 <= st <= 70:
            part_lifted = True
        if st in (0, 80, 90, 100, 230, 235, 240):
            part_lifted = False

        rows.append(
            {
                "Time_s": t,
                "State": st,
                "BrakeRelease": int(prot["brake_release"]),
                "Bus_V": v_bus,
                "Q2_rad": float(q[1]),
                "QRef2_rad": float(res["q_ref_rad"][1]),
                "TauCmd2_Nm": float(res["tau_cmd_nm"][1]),
                "GripCmd_N": float(res["grip_cmd_n"]),
            }
        )

        disc = bool(res["sup"]["disconnect"])
        if disc:
            prev_disc = True
            precharge = False
            pre_t = 0.0
        elif prev_disc:
            prev_disc = False
            precharge = True
            pre_t = 0.0
        if disc:
            r_feed, v_src = 1e6, 0.0
        elif precharge:
            r_feed, v_src = 2.5, 24.0
            pre_t += 0.002
            if v_bus >= 22.8 or pre_t + 1e-10 >= 0.150:
                precharge = False
        else:
            r_feed, v_src = 0.22, 24.0
        i_feed = (v_src - v_bus) / r_feed
        i_load = 1.5 if disc else 0.65
        v_bus = min(24.5, max(0.0, v_bus + 0.002 * (i_feed - i_load) / 0.015))

        grip_tgt = float(res["grip_cmd_n"]) if (prot["enabled"][6] and res["grip_cmd_n"] > 0.0 and st >= 35) else (0.0 if prot["enabled"][6] else grip_n)
        grip_n += (0.002 / 0.06) * (grip_tgt - grip_n)

        if not prot["brake_release"]:
            if not brake_latched:
                q_latch = q.copy()
                brake_latched = True
        else:
            brake_latched = False
        g_load = ctrl.urdf.gravity_torque(q, payload_kg=(0.120 if part_lifted else 0.0))
        for _sub in range(2):
            for j in range(6):
                tau_brk = (-120.0 * (q[j] - q_latch[j]) - 4.0 * dq[j]) if (brake_latched and 1 <= j <= 4) else 0.0
                ddq = (float(res["tau_cmd_nm"][j]) - float(g_load[j]) - b_vis[j] * float(dq[j]) + tau_brk) / float(j_eff[j])
                dq[j] += 0.001 * ddq
                q[j] += 0.001 * dq[j]
    return rows


def unique_ordered(seq: list[int]) -> list[int]:
    out = []
    for v in seq:
        if not out or out[-1] != v:
            out.append(v)
    return out


def verify_and_plot() -> None:
    cpp_bench = json.loads((OUTPUT / "c3_cpp_bench.json").read_text(encoding="utf-8"))

    # Load task path for Python SIL
    t_list, q_list = [], []
    with (OUTPUT / "c3_task_path.csv").open("r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            t_list.append(float(r["TaskClock_s"]))
            q_list.append([float(r[f"q{j}"]) for j in range(1, 7)])
    task_t = np.asarray(t_list)
    task_q = np.asarray(q_list)
    home = task_q[0].copy()

    py_rows = run_python_sil(home, task_t, task_q)
    with (OUTPUT / "c3_cpp_sil_trace.csv").open("r", encoding="utf-8") as f:
        cpp_rows = list(csv.DictReader(f))
    with (OUTPUT / "c3_systemsim_truth.csv").open("r", encoding="utf-8") as f:
        sim_rows = list(csv.DictReader(f))
    with (OUTPUT / "c3_sil_inputs.csv").open("r", encoding="utf-8") as f:
        in_rows = list(csv.DictReader(f))

    assert len(py_rows) == len(cpp_rows) == len(sim_rows) == len(in_rows)

    keys_check = [
        "State", "FaultCode", "Homed", "CycleRejected", "ResetAccepted",
        "Brownout", "Undervoltage", "BrakeRelease", "ClearElectrical", "RefMode", "EnabledMask",
    ]
    cpp_vs_py_mismatches = 0
    max_replay_ff_diff = 0.0
    max_replay_qref_diff = 0.0
    max_replay_tau_diff = 0.0
    max_replay_grip_diff = 0.0
    for pr, cr in zip(py_rows, cpp_rows):
        for k in keys_check:
            if pr[k] != int(cr[k]):
                cpp_vs_py_mismatches += 1
        max_replay_ff_diff = max(max_replay_ff_diff, abs(pr["GravityFfJ2"] - float(cr["GravityFfJ2"])))
        max_replay_qref_diff = max(max_replay_qref_diff, abs(pr["QRefJ2"] - float(cr["QRefJ2"])))
        max_replay_tau_diff = max(max_replay_tau_diff, abs(pr["TauCmdJ2"] - float(cr["TauCmdJ2"])))
        max_replay_grip_diff = max(max_replay_grip_diff, abs(pr["GripCmdN"] - float(cr["GripCmdN"])))

    # Verify closed-loop dynamical SIL C++17 vs Python parity
    cl_py = (
        run_python_closed_loop(home, task_t, task_q, 10.9, False)
        + run_python_closed_loop(home, task_t, task_q, 16.2, True)
    )
    with (OUTPUT / "c3_cpp_closed_loop.csv").open("r", encoding="utf-8") as f:
        cl_cpp = list(csv.DictReader(f))
    assert len(cl_py) == len(cl_cpp)
    cl_state_mismatch = sum(1 for a, b in zip(cl_py, cl_cpp) if a["State"] != int(b["State"]) or a["BrakeRelease"] != int(b["BrakeRelease"]))
    cl_max_q_diff = max(abs(a["Q2_rad"] - float(b["Q2_rad"])) for a, b in zip(cl_py, cl_cpp))
    cl_max_tau_diff = max(abs(a["TauCmd2_Nm"] - float(b["TauCmd2_Nm"])) for a, b in zip(cl_py, cl_cpp))
    cl_max_bus_diff = max(abs(a["Bus_V"] - float(b["Bus_V"])) for a, b in zip(cl_py, cl_cpp))

    scen_reports = {}
    all_passed = True
    for sc in SIL_SCENARIOS:
        idx = [i for i, r in enumerate(cpp_rows) if r["Scenario"] == sc]
        c_sc = [cpp_rows[i] for i in idx]
        s_sc = [sim_rows[i] for i in idx]
        in_sc = [in_rows[i] for i in idx]
        n = len(idx)

        st_cpp = [int(r["State"]) for r in c_sc]
        st_sim = [int(r["State"]) for r in s_sc]
        br_cpp = [int(r["BrakeRelease"]) for r in c_sc]
        br_sim = [int(r["BrakeRelease"]) for r in s_sc]
        fl_cpp = [int(r["FaultCode"]) for r in c_sc]
        fl_sim = [int(r["FaultCode"]) for r in s_sc]
        en_cpp = [int(r["EnabledMask"]) for r in c_sc]
        en_sim = [int(r["EnabledMask"]) for r in s_sc]

        phase_seq_match = (unique_ordered(st_cpp) == unique_ordered(st_sim))
        end_match = (st_cpp[-1] == st_sim[-1]) and (fl_cpp[-1] == fl_sim[-1])
        st_agree = 100.0 * sum(a == b for a, b in zip(st_cpp, st_sim)) / n
        br_agree = 100.0 * sum(a == b for a, b in zip(br_cpp, br_sim)) / n

        # Measure PreTorqueLeadMs where recovery happens
        pre_lead_cpp = None
        pre_lead_sim = None
        if sc in ("ControlledReset", "LoadedPowerLoss_OnlineRecovery", "EncoderFault_OnlineRecovery"):
            if sc == "ControlledReset":
                win_start = 1.77
            elif sc.startswith("LoadedPowerLoss"):
                win_start = 6.55
            else:
                win_start = 3.55
            t_vec = [float(r["Time_s"]) for r in c_sc]
            r_c = next((t_vec[k] for k in range(n) if t_vec[k] >= win_start and en_cpp[k] == 127), None)
            b_c = next((t_vec[k] for k in range(n) if t_vec[k] >= win_start and br_cpp[k] == 1), None)
            r_s = next((t_vec[k] for k in range(n) if t_vec[k] >= win_start and en_sim[k] == 127), None)
            b_s = next((t_vec[k] for k in range(n) if t_vec[k] >= win_start and br_sim[k] == 1), None)
            if r_c is not None and b_c is not None:
                pre_lead_cpp = round((b_c - r_c) * 1000.0, 2)
            if r_s is not None and b_s is not None:
                pre_lead_sim = round((b_s - r_s) * 1000.0, 2)

        pre_ok = True
        if sc in ("ControlledReset", "LoadedPowerLoss_OnlineRecovery", "EncoderFault_OnlineRecovery"):
            pre_ok = (pre_lead_cpp == 60.0) and (pre_lead_sim == 60.0)
        sc_ok = (cpp_vs_py_mismatches == 0) and phase_seq_match and end_match and (st_agree >= 99.0) and (br_agree >= 99.0) and pre_ok
        if not sc_ok:
            all_passed = False

        scen_reports[sc] = {
            "Ticks": n,
            "PhaseSequenceMatch": phase_seq_match,
            "OrderedPhasesCpp": unique_ordered(st_cpp),
            "OrderedPhasesSystemSim": unique_ordered(st_sim),
            "FinalStateAndFaultMatch": end_match,
            "StateTickAgreementPct": round(st_agree, 3),
            "BrakeReleaseTickAgreementPct": round(br_agree, 3),
            "PreTorqueLeadCppMs": pre_lead_cpp,
            "PreTorqueLeadSystemSimMs": pre_lead_sim,
            "Passed": sc_ok,
        }

    grav_ok = cpp_bench["MaxGravityFfErrVsMatlabNm"] < 1e-4
    rt_ok = cpp_bench["P99StepUs"] < 2000.0
    field_ok = (max_replay_ff_diff < 1e-7) and (max_replay_qref_diff < 1e-7) and (max_replay_tau_diff < 1e-7) and (max_replay_grip_diff < 1e-7)
    cl_ok = (cl_state_mismatch == 0) and (cl_max_q_diff < 1e-6) and (cl_max_tau_diff < 1e-6) and (cl_max_bus_diff < 1e-6)
    if not (grav_ok and rt_ok and cpp_vs_py_mismatches == 0 and field_ok and cl_ok):
        all_passed = False

    report = {
        "Cpp17VsPythonMismatchedFieldsTotal": cpp_vs_py_mismatches,
        "Cpp17VsPythonReplayContinuousMaxErr": {
            "GravityFfJ2Nm": max_replay_ff_diff,
            "QRefJ2Rad": max_replay_qref_diff,
            "TauCmdJ2Nm": max_replay_tau_diff,
            "GripCmdN": max_replay_grip_diff,
        },
        "ClosedLoopDynamicalSil": {
            "Scenarios": ["CL_NominalPickPlace", "CL_PowerLossAndRecovery"],
            "TotalClosedLoopTicks": len(cl_cpp),
            "StateAndBrakeMismatchCount": cl_state_mismatch,
            "MaxQ2ParityErrRad": cl_max_q_diff,
            "MaxTauCmd2ParityErrNm": cl_max_tau_diff,
            "MaxBusVParityErrV": cl_max_bus_diff,
            "Passed": cl_ok,
        },
        "Cpp17Benchmark": cpp_bench,
        "Scenarios": scen_reports,
        "AllSilGatesPassed": all_passed,
    }
    out_json = OUTPUT / "c3_sil_parity_report.json"
    out_json.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    if not all_passed:
        raise RuntimeError(f"C3 SIL parity failed! See {out_json}")

    # Render clean 2x2 SIL verification figure
    plt.rcParams.update({"font.size": 9.0, "axes.titlesize": 10.2})
    fig, axs = plt.subplots(2, 2, figsize=(15.4, 9.6), dpi=220)

    def get_sc(sc_name: str):
        idx = [i for i, r in enumerate(cpp_rows) if r["Scenario"] == sc_name]
        t = np.array([float(cpp_rows[i]["Time_s"]) for i in idx])
        st_c = np.array([int(cpp_rows[i]["State"]) for i in idx])
        st_s = np.array([int(sim_rows[i]["State"]) for i in idx])
        br_c = np.array([int(cpp_rows[i]["BrakeRelease"]) for i in idx])
        br_s = np.array([int(sim_rows[i]["BrakeRelease"]) for i in idx])
        en_c = np.array([1 if int(cpp_rows[i]["EnabledMask"]) == 127 else 0 for i in idx])
        bus = np.array([float(in_rows[i]["Bus_V"]) for i in idx])
        return t, st_c, st_s, br_c, br_s, en_c, bus

    # Panel A: LoadedPowerLoss_OnlineRecovery zoom & timeline
    ax = axs[0, 0]
    t, st_c, st_s, br_c, br_s, en_c, bus = get_sc("LoadedPowerLoss_OnlineRecovery")
    ax.plot(t, st_s, "-", color="#2563eb", lw=2.3, label="SystemSim State")
    ax.plot(t, st_c, "--", color="#f97316", lw=1.7, label="C++17 SIL Core State")
    ax.axvspan(6.60, 6.66, color="#dcfce7", alpha=0.85, label="60 ms Pre-Torque Lead")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Supervisory Phase State")
    ax.set_xlim(4.8, 16.2)
    ax.set_ylim(-10, 265)
    ax.grid(alpha=0.25, linestyle=":")
    ax2 = ax.twinx()
    ax2.plot(t, br_c * 0.9 + 0.05, ":", color="#16a34a", lw=1.4, label="BrakeRelease (C++17)")
    ax2.plot(t, en_c * 0.9 + 0.05, "-.", color="#7c3aed", lw=1.2, label="DrivesEnabled (C++17)")
    ax2.set_ylabel("Brake / Enable Logic (0/1)")
    ax2.set_ylim(-0.08, 1.15)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="center", bbox_to_anchor=(0.45, 0.34), fontsize=7.6, framealpha=0.95)
    ax.set_title("A. Loaded Power-Loss & Online Pre-Torque Recovery (SIL)", fontweight="bold", pad=8)

    # Panel B: EncoderFault_OnlineRecovery
    ax = axs[0, 1]
    t, st_c, st_s, br_c, br_s, en_c, _ = get_sc("EncoderFault_OnlineRecovery")
    ax.plot(t, st_s, "-", color="#2563eb", lw=2.3, label="SystemSim State")
    ax.plot(t, st_c, "--", color="#f97316", lw=1.7, label="C++17 SIL Core State")
    ax.axvspan(2.60, 3.40, color="#fee2e2", alpha=0.65, label="J5 Encoder Dropout [2.6, 3.4) s")
    ax.axvspan(3.60, 3.66, color="#dcfce7", alpha=0.85, label="60 ms Pre-Torque Lead")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Supervisory Phase State")
    ax.set_xlim(1.5, 7.2)
    ax.set_ylim(-10, 265)
    ax.grid(alpha=0.25, linestyle=":")
    ax2 = ax.twinx()
    ax2.plot(t, br_c * 0.9 + 0.05, ":", color="#16a34a", lw=1.5, label="BrakeRelease (C++17)")
    ax2.set_ylabel("BrakeRelease (0/1)")
    ax2.set_ylim(-0.08, 1.15)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="center right", bbox_to_anchor=(0.98, 0.44), fontsize=7.5, framealpha=0.95)
    ax.set_title("B. J5 Encoder Fault Isolation & Online Recovery (SIL)", fontweight="bold", pad=8)

    # Panel C: Tick-by-Tick Agreement across all 5 SIL Scenarios
    ax = axs[1, 0]
    short_names = ["Nominal", "STO\nReset", "PowerLoss", "PL_Recovery", "MissedGrip\nNonHome", "Encoder\nRecovery"]
    st_agrees = [scen_reports[s]["StateTickAgreementPct"] for s in SIL_SCENARIOS]
    br_agrees = [scen_reports[s]["BrakeReleaseTickAgreementPct"] for s in SIL_SCENARIOS]
    xb = np.arange(len(SIL_SCENARIOS))
    w = 0.36
    b1 = ax.bar(xb - w / 2, st_agrees, w, color="#2563eb", label="State Tick Agreement vs SystemSim (%)")
    b2 = ax.bar(xb + w / 2, br_agrees, w, color="#16a34a", label="BrakeRelease Tick Agreement (%)")
    ax.axhline(99.0, color="#dc2626", ls="--", lw=1.3, label="Min SIL Parity Gate (99.0%)")
    ax.set_ylim(97.5, 100.8)
    ax.set_xticks(xb)
    ax.set_xticklabels(short_names, fontsize=8.0)
    ax.set_ylabel("500 Hz Tick Agreement (%)")
    ax.set_title(f"C. 6-Scenario SIL Tick Parity ({cpp_bench['TotalTicks']} Ticks, C++/Py Mismatch={cpp_vs_py_mismatches})", fontweight="bold", pad=8)
    ax.grid(axis="y", alpha=0.25, linestyle=":")
    ax.legend(loc="lower right", fontsize=7.8, framealpha=0.94)
    for bar, v in list(zip(b1, st_agrees)) + list(zip(b2, br_agrees)):
        ax.text(bar.get_x() + bar.get_width() / 2, v + 0.08, f"{v:.2f}%", ha="center", va="bottom", fontsize=7.3, fontweight="bold")

    # Panel D: C++17 500 Hz Real-Time Execution Latency & Gravity FF Parity
    ax = axs[1, 1]
    lat_labels = ["Mean\nStep (us)", "P99\nStep (us)", "Max\nStep (us)", "500 Hz Real-Time\nPeriod Budget (us)"]
    lat_vals = [cpp_bench["MeanStepUs"], cpp_bench["P99StepUs"], cpp_bench["MaxStepUs"], cpp_bench["Budget500HzUs"]]
    bar_cols = ["#0284c7", "#0d9488", "#f59e0b", "#64748b"]
    bars = ax.bar(np.arange(4), lat_vals, 0.52, color=bar_cols)
    ax.set_yscale("log")
    ax.set_ylim(0.01, 8000.0)
    ax.set_xticks(np.arange(4))
    ax.set_xticklabels(lat_labels, fontsize=8.5)
    ax.set_ylabel("Execution Time per Control Tick (us, log)")
    ax.set_title("D. Standalone C++17 Controller Real-Time Timing & Gravity Parity", fontweight="bold", pad=8)
    ax.grid(axis="y", which="both", alpha=0.25, linestyle=":")
    for bar, v in zip(bars, lat_vals):
        ax.text(bar.get_x() + bar.get_width() / 2, v * 1.18, f"{v:.2f} us" if v < 100 else f"{v:.1f} us",
                ha="center", va="bottom", fontsize=8.2, fontweight="bold")
    ax.text(
        0.04, 0.94,
        f"g++ 17 (-O2) Gravity FF vs 54 MATLAB Poses:\n"
        f"Max Error = {cpp_bench['MaxGravityFfErrVsMatlabNm']:.2e} N·m (gate < 1e-4)\n"
        f"Replay Parity: 0/{cpp_bench['TotalTicks']} discrete, max tau diff={max_replay_tau_diff:.1e} Nm\n"
        f"ClosedLoop SIL ({len(cl_cpp)} ticks): max |dQ2|={cl_max_q_diff:.1e} rad, max |dTau|={cl_max_tau_diff:.1e} Nm",
        transform=ax.transAxes, va="top", ha="left", fontsize=7.9,
        bbox=dict(boxstyle="round,pad=0.35", fc="#f8fafc", ec="#0284c7", alpha=0.95),
    )

    fig.suptitle("Milestone C3: Standalone C++17 / Python 500 Hz Control Core SIL Verification", fontsize=12.4, fontweight="bold", y=1.00)
    fig.tight_layout()
    out_png = OUTPUT / "c3-sil-controller-parity.png"
    fig.savefig(out_png, dpi=220, bbox_inches="tight")
    plt.close(fig)
    print(f"[C3 Verify] ALL SIL GATES PASSED -> {out_json}, {out_png}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--prepare", action="store_true")
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    if args.prepare:
        prepare()
    if args.verify:
        verify_and_plot()


if __name__ == "__main__":
    main()
