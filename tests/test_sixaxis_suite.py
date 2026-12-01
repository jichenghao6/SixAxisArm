"""Open-source regression, parity, and hygiene test suite for SixAxisArm."""

from __future__ import annotations

import csv
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
UC_DIR = REPO_ROOT / "stages" / "SixAxisArm-UniversalControl"
UC_SRC = UC_DIR / "source"
ROBUST_OUT = REPO_ROOT / "stages" / "SixAxisArm-Robustness" / "output"
ELEC_OUT = REPO_ROOT / "stages" / "SixAxisArm-ElectricalSim" / "output"
SYS_OUT = REPO_ROOT / "stages" / "SixAxisArm-SystemSim" / "output"

if str(UC_SRC) not in sys.path:
    sys.path.insert(0, str(UC_SRC))

from controller_core import DriverProtection, SixAxisControllerCore  # noqa: E402
from ik_and_planner import SoeUniversalPlanner  # noqa: E402
from kinematics_dynamics import SixAxisURDFModel  # noqa: E402


def test_urdf_models_valid() -> None:
    for rel in ("urdf/SixAxisArm.urdf", "urdf/SixAxisArm_TrackB_40to1.urdf"):
        path = UC_DIR / rel
        assert path.exists(), f"Missing URDF: {path}"
        tree = ET.parse(path)
        root = tree.getroot()
        assert root.tag == "robot"
        joints = root.findall("joint")
        assert len(joints) >= 6


def test_bom_and_export_tooling() -> None:
    bom_csv = REPO_ROOT / "BOM.csv"
    bom_md = REPO_ROOT / "BOM.md"
    assert bom_csv.exists() and bom_md.exists()
    with bom_csv.open(encoding="utf-8-sig", newline="") as fh:
        rows = list(csv.DictReader(fh))
    assert len(rows) >= 6
    assert "Item" in rows[0] and "Baseline_Part_Or_Spec" in rows[0] and "HardwareAudit_Recommended_Spec" in rows[0]

    for rel_tool in (
        "tools/Export-Step.ps1",
        "tools/Resolve-SolidWorks.ps1",
        "tools/rebind_model_meshes.m",
        "stages/SixAxisArm-UniversalControl/CMakeLists.txt",
        "requirements.txt",
    ):
        assert (REPO_ROOT / rel_tool).exists(), f"Missing open-source artifact: {rel_tool}"

    step_path = REPO_ROOT / "cad" / "SixAxisArm_AllDrives.STEP"
    assert step_path.exists() and step_path.stat().st_size < 45 * 1024 * 1024
    with step_path.open(encoding="utf-8", errors="ignore") as fh:
        assert fh.readline().strip().startswith("ISO-10303-21;")


def test_phase1_phase2_verified_reports() -> None:
    c1 = json.loads((UC_DIR / "output" / "c1_parity_report.json").read_text(encoding="utf-8"))
    assert c1["MATLAB_importrobot_vs_CAD_Ref"]["PassedAllGates"] is True
    assert c1["Python_URDF_RNE_vs_MATLAB_Ref"]["PassedAllGates"] is True
    assert c1["Python_URDF_RNE_vs_MATLAB_Ref"]["MaxFkPosErrM"] <= 1e-12
    assert c1["Python_URDF_RNE_vs_MATLAB_Ref"]["MaxRneTorqueErrNm"] <= 1e-9

    c2_ik = json.loads((UC_DIR / "output" / "c2_ik_benchmark.json").read_text(encoding="utf-8"))
    assert c2_ik["ConvergedCount"] == 100
    assert c2_ik["ColdStartBenchmark"]["ConvergedCount"] == 100

    c2_sim = json.loads((UC_DIR / "output" / "c2_multipose_sim_results.json").read_text(encoding="utf-8"))
    assert c2_sim["TotalTasks"] == 8
    assert c2_sim["PassedTasks"] == 8

    c3 = json.loads((UC_DIR / "output" / "c3_sil_parity_report.json").read_text(encoding="utf-8"))
    assert c3["Cpp17VsPythonMismatchedFieldsTotal"] == 0
    assert c3["ClosedLoopDynamicalSil"]["Passed"] is True
    assert c3["ClosedLoopDynamicalSil"]["TotalClosedLoopTicks"] == 13552

    el = json.loads((ELEC_OUT / "electrical_validation.json").read_text(encoding="utf-8"))
    assert el["Nominal"]["MinimumBusV"] >= 23.5
    assert el["Nominal"]["EncoderFractionalTickError"] < 1e-9

    sys_rep = json.loads((SYS_OUT / "system_validation.json").read_text(encoding="utf-8"))
    assert sys_rep["Nominal"]["CompletedPickPlace"] is True
    assert sys_rep["LoadedPowerLoss"]["PayloadHeldAtEnd"] is True
    assert sys_rep["LoadedPowerLoss_NoFailSafe"]["CubeDropAfterOpenMm"] > 90.0

    b1 = json.loads((ROBUST_OUT / "b1_workspace_and_decomposition.json").read_text(encoding="utf-8"))
    assert b1["LumpedThermalModel"]["TotalHeatReductionWithBrakeTrackBvsBasePct"] >= 9.0

    b2 = json.loads((ROBUST_OUT / "b2_structural_fea.json").read_text(encoding="utf-8"))
    checks = b2["AcceptanceChecks"]
    assert sum(1 for v in checks.values() if v) == 10
    assert b2["FullArmComplianceAndFrequency"]["Payload_120g"]["FirstNaturalFrequencyHz"] > 8.0

    b3 = json.loads((ROBUST_OUT / "b3_safety_operating_envelope.json").read_text(encoding="utf-8"))
    assert b3["TotalSimscapeSweepCases"] == 27
    assert b3["PassedSweepCases"] == 21

    audit = json.loads((ROBUST_OUT / "hardware_alignment_audit.json").read_text(encoding="utf-8"))
    assert audit["CommercialShaftAudit"]["J1"]["ListedCodeIsSingleShaft"] is True
    assert audit["CommercialShaftAudit"]["J3"]["RequiredReplacement"].startswith("14HS20-1504D")

    p2 = json.loads((ROBUST_OUT / "phase2_fidelity_and_trackb.json").read_text(encoding="utf-8"))
    assert p2["TrackB_Nominal_120g"]["Passed"] is True
    assert p2["TrackB_Nominal_200g"]["Passed"] is True
    assert p2["TrackB_PowerLoss_200g"]["PayloadHeldAtEnd"] is True


def test_python_urdf_kinematics_and_dynamics() -> None:
    model = SixAxisURDFModel(UC_DIR / "urdf" / "SixAxisArm.urdf")
    q_home = np.zeros(6, dtype=np.float64)
    fk = model.forward_kinematics(q_home)
    assert "tool0" in fk
    assert fk["tool0"].shape == (4, 4)

    g0 = model.gravity_torque(q_home, payload_kg=0.0)
    g200 = model.gravity_torque(q_home, payload_kg=0.200)
    assert g0.shape == (6,) and g200.shape == (6,)
    assert np.all(np.isfinite(g200))
    assert abs(float(g200[1] - g0[1])) > 0.05


def test_soe_planner_and_protection_guards() -> None:
    model = SixAxisURDFModel(UC_DIR / "urdf" / "SixAxisArm.urdf")
    planner = SoeUniversalPlanner(model)

    ok_low, reasons_low = planner.evaluate_soe_gate((0.23, 0.08), (0.21, 0.16), 50.0, "TrackB_40to1")
    assert not ok_low and any("80 g" in r for r in reasons_low)

    ok_reach, _ = planner.evaluate_soe_gate((0.295, 0.095), (0.22, 0.16), 120.0, "TrackA_20to1")
    assert not ok_reach

    ok_tb, reasons_tb = planner.evaluate_soe_gate((0.28, 0.12), (0.18, 0.24), 200.0, "TrackB_40to1")
    assert ok_tb and reasons_tb == []

    prot = DriverProtection()
    nan_step = prot.step(float("nan"), [True] * 7, [True] * 7, False)
    assert not any(nan_step["enabled"]) and nan_step["brownout"] is True

    core = SixAxisControllerCore(UC_DIR / "urdf" / "SixAxisArm.urdf")
    q0 = np.zeros(6, dtype=np.float64)
    core.configure(q0, np.array([0.0, 1.0]), np.vstack([q0, q0]))
    res = core.step([False] * 5, q0, np.zeros(6), 0.0, 0.0, 0.0, 24.0, [True] * 7)
    assert math.isfinite(float(res["gravity_ff_nm"][1]))


def test_repo_privacy_and_portability_hygiene() -> None:
    email_pat = re.compile(r"\b\d{11}@[A-Za-z0-9.-]+\.[A-Za-z]{2,}\b")
    win_user_pat = re.compile(r"[A-Za-z]:[/\\]Users[/\\][^/\\]+[/\\]")
    sw_local_pat = re.compile(r"[A-Za-z]:[/\\]sw" + r"2024", re.IGNORECASE)

    text_exts = {".py", ".ps1", ".cs", ".cpp", ".h", ".m", ".json", ".md", ".txt", ".csv", ".cmake", ".urdf"}
    for p in REPO_ROOT.rglob("*"):
        if not p.is_file():
            continue
        if ".git" in p.parts or "__pycache__" in p.parts or ".pytest_cache" in p.parts:
            continue
        assert p.stat().st_size < 45 * 1024 * 1024, f"File exceeds 45 MB limit: {p}"
        if p.name == "LICENSE" or p.name == "CMakeLists.txt" or p.suffix.lower() in text_exts:
            txt = p.read_text(encoding="utf-8-sig", errors="ignore")
            assert not email_pat.search(txt), f"Personal phone-email found in {p}"
            assert not win_user_pat.search(txt), f"Hardcoded Windows user path found in {p}"
            assert not sw_local_pat.search(txt), f"Hardcoded SolidWorks path found in {p}"
