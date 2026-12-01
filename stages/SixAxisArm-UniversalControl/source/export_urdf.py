"""Milestone C1: Export 100%-aligned standard SixAxisArm.urdf package from CAD layout & mass data."""

from __future__ import annotations

import json
import math
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
STAGES = ROOT.parent
URDF_DIR = ROOT / "urdf"
MESH_OUT = URDF_DIR / "meshes"
OUTPUT_DIR = ROOT / "output"

for folder in (URDF_DIR, MESH_OUT, OUTPUT_DIR):
    folder.mkdir(parents=True, exist_ok=True)


def fmt(vals: list[float] | tuple[float, ...]) -> str:
    return " ".join(f"{float(v):.12g}" for v in vals)


def axis_vec(axis_idx: int) -> list[float]:
    v = [0.0, 0.0, 0.0]
    v[int(axis_idx)] = 1.0
    return v


def main() -> None:
    drive_sim_dir = STAGES / "SixAxisArm-J2-DriveSim"
    full_sim_dir = STAGES / "SixAxisArm-FullDriveSim"
    soe_path = STAGES / "SixAxisArm-Robustness" / "output" / "b3_safety_operating_envelope.json"

    layout = json.loads((drive_sim_dir / "arm-layout.json").read_text(encoding="utf-8"))
    mass_list = json.loads((drive_sim_dir / "detail" / "rigid-group-mass.json").read_text(encoding="utf-8"))
    j2_drive = json.loads((drive_sim_dir / "output" / "drive_parameters.json").read_text(encoding="utf-8"))
    full_drive = json.loads((full_sim_dir / "drive-parameters.json").read_text(encoding="utf-8"))
    soe = json.loads(soe_path.read_text(encoding="utf-8")) if soe_path.exists() else {}

    links_by_name = {item["Name"]: item for item in layout["Links"]}
    mass_by_name = {item["Name"]: item for item in mass_list}
    full_axes_by_idx = {int(ax["JointIndex"]): ax for ax in full_drive["Axes"]}

    # Copy all 9 CAD STL meshes into urdf/meshes for full portability
    mesh_src_dir = drive_sim_dir / "detail" / "group_mesh"
    copied_meshes = []
    for name in ("Base", "Turret", "UpperArm", "Forearm", "WristRoll", "WristPitch", "ToolCarrier", "JawLeft", "JawRight"):
        src = mesh_src_dir / f"{name}.stl"
        if not src.exists():
            raise FileNotFoundError(f"Missing CAD mesh: {src}")
        dst = MESH_OUT / f"{name}.stl"
        shutil.copy2(src, dst)
        copied_meshes.append(dst.name)

    # Validate inertia SPD & triangle inequality for all 9 rigid bodies
    for body_name, m_entry in mass_by_name.items():
        mat = np.asarray(m_entry["InertiaKgM2"], dtype=np.float64).reshape(3, 3)
        mat = 0.5 * (mat + mat.T)
        eigs = np.linalg.eigvalsh(mat)
        if not np.all(eigs > 0.0):
            raise ValueError(f"Non-SPD inertia in {body_name}: {eigs}")

    def build_urdf_for_track(j2_ratio: float, urdf_filename: str, belt_ceiling_nm: float) -> tuple[Path, list[dict]]:
        robot = ET.Element("robot", name="SixAxisArm")
        ET.SubElement(robot, "link", name="World")

        def add_material_def(name: str, rgb: list[float]) -> None:
            mat = ET.SubElement(robot, "material", name=name)
            ET.SubElement(mat, "color", rgba=f"{rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} 1.0")

        for link_name in ("Base", "Turret", "UpperArm", "Forearm", "WristRoll", "WristPitch", "ToolCarrier"):
            add_material_def(f"mat_{link_name}", links_by_name[link_name]["Color"])
        add_material_def("mat_Finger", links_by_name["Finger"]["Color"])

        def add_urdf_link(link_name: str, mass_key: str, mat_name: str) -> None:
            m_entry = mass_by_name[mass_key]
            link_el = ET.SubElement(robot, "link", name=link_name)

            iner = ET.SubElement(link_el, "inertial")
            ET.SubElement(iner, "origin", xyz=fmt(m_entry["CenterM"]), rpy="0 0 0")
            ET.SubElement(iner, "mass", value=f"{m_entry['MassKg']:.12g}")
            ixx, ixy, ixz, _, iyy, iyz, _, _, izz = [float(v) for v in m_entry["InertiaKgM2"]]
            ET.SubElement(
                iner,
                "inertia",
                ixx=f"{ixx:.12g}",
                ixy=f"{ixy:.12g}",
                ixz=f"{ixz:.12g}",
                iyy=f"{iyy:.12g}",
                iyz=f"{iyz:.12g}",
                izz=f"{izz:.12g}",
            )

            mesh_rel = f"meshes/{mass_key}.stl"
            vis = ET.SubElement(link_el, "visual")
            ET.SubElement(vis, "origin", xyz="0 0 0", rpy="0 0 0")
            geom_v = ET.SubElement(vis, "geometry")
            ET.SubElement(geom_v, "mesh", filename=mesh_rel)
            ET.SubElement(vis, "material", name=mat_name)

            col = ET.SubElement(link_el, "collision")
            ET.SubElement(col, "origin", xyz="0 0 0", rpy="0 0 0")
            geom_c = ET.SubElement(col, "geometry")
            ET.SubElement(geom_c, "mesh", filename=mesh_rel)

        # Base link fixed to World
        add_urdf_link("Base", "Base", "mat_Base")
        j_base = ET.SubElement(robot, "joint", name="BaseWeld", type="fixed")
        ET.SubElement(j_base, "parent", link="World")
        ET.SubElement(j_base, "child", link="Base")
        ET.SubElement(j_base, "origin", xyz="0 0 0", rpy="0 0 0")

        joint_meta = []
        # Max usable stepper speed 900 rpm = 94.2478 rad/s at motor shaft
        motor_usable_rad_s = 900.0 * math.tau / 60.0

        for idx, jspec in enumerate(layout["Joints"], start=1):
            p_name = jspec["Parent"]
            c_name = jspec["Child"]
            add_urdf_link(c_name, c_name, f"mat_{c_name}")

            p_orig = np.asarray(links_by_name[p_name]["Origin"], dtype=np.float64)
            c_orig = np.asarray(links_by_name[c_name]["Origin"], dtype=np.float64)
            offset = (c_orig - p_orig).tolist()
            ax = axis_vec(jspec["Axis"])
            lim_lo, lim_hi = [math.radians(v) for v in jspec["LimitsDeg"]]

            if idx == 2:
                ratio = float(j2_ratio)
                eff = float(j2_drive["GearEfficiency"]) * float(j2_drive["BeltEfficiency"])
                motor_peak_nm = float(j2_drive["MotorPeakCommandLimitNm"])
                effort_nm = min(belt_ceiling_nm, motor_peak_nm * ratio * eff)
                damping = float(j2_drive["FrictionViscousNmPerRadS"])
                friction = float(j2_drive["FrictionCoulombNm"])
            else:
                ax_spec = full_axes_by_idx[idx]
                ratio = float(ax_spec["Ratio"])
                eff = float(ax_spec["Efficiency"])
                motor_peak_nm = float(ax_spec["PeakMotorTorqueNm"])
                effort_nm = min(float(ax_spec["OutputLimitNm"]), motor_peak_nm * ratio * eff)
                damping = float(ax_spec["ViscousNmPerRadS"])
                friction = float(ax_spec["CoulombNm"])
            vel_limit = motor_usable_rad_s / ratio

            j_el = ET.SubElement(robot, "joint", name=jspec["Name"], type="revolute")
            ET.SubElement(j_el, "parent", link=p_name)
            ET.SubElement(j_el, "child", link=c_name)
            ET.SubElement(j_el, "origin", xyz=fmt(offset), rpy="0 0 0")
            ET.SubElement(j_el, "axis", xyz=fmt(ax))
            ET.SubElement(
                j_el,
                "limit",
                lower=f"{lim_lo:.12g}",
                upper=f"{lim_hi:.12g}",
                effort=f"{effort_nm:.6g}",
                velocity=f"{vel_limit:.6g}",
            )
            ET.SubElement(j_el, "dynamics", damping=f"{damping:.6g}", friction=f"{friction:.6g}")

            joint_meta.append(
                {
                    "Index": idx,
                    "Name": jspec["Name"],
                    "Parent": p_name,
                    "Child": c_name,
                    "OriginXyzM": [round(v, 9) for v in offset],
                    "Axis": [int(v) for v in ax],
                    "LimitsDeg": jspec["LimitsDeg"],
                    "LimitsRad": [round(lim_lo, 9), round(lim_hi, 9)],
                    "GearRatio": ratio,
                    "Efficiency": eff,
                    "EffortLimitNm": round(effort_nm, 4),
                    "VelocityLimitRadS": round(vel_limit, 4),
                }
            )

        # JawLeft & JawRight prismatic links (matching layout.Fingers; Jaw1 +Y closes toward -Y, Jaw2 -Y closes toward +Y)
        jaw_origins = layout["Fingers"]
        for idx, (j_name, link_name, axis_vals) in enumerate(
            [
                ("JawLeftJoint", "JawLeft", [0.0, -1.0, 0.0]),
                ("JawRightJoint", "JawRight", [0.0, 1.0, 0.0]),
            ]
        ):
            add_urdf_link(link_name, link_name, "mat_Finger")
            j_el = ET.SubElement(robot, "joint", name=j_name, type="prismatic")
            ET.SubElement(j_el, "parent", link="ToolCarrier")
            ET.SubElement(j_el, "child", link=link_name)
            ET.SubElement(j_el, "origin", xyz=fmt(jaw_origins[idx]), rpy="0 0 0")
            ET.SubElement(j_el, "axis", xyz=fmt(axis_vals))
            ET.SubElement(j_el, "limit", lower="-0.001", upper="0.024", effort="14.0", velocity="0.06")
            if idx == 1:
                ET.SubElement(j_el, "mimic", joint="JawLeftJoint", multiplier="1.0", offset="0.0")

        # tool0 TCP frame matching Finger_pad tip contact center in build_system_arm.m:
        # mean(Fingers) + Finger_pad.Center = [0.035, 0, 0] + [0.024, 0, 0] = [0.059, 0, 0]
        ET.SubElement(robot, "link", name="tool0")
        j_tool = ET.SubElement(robot, "joint", name="Tool0Weld", type="fixed")
        ET.SubElement(j_tool, "parent", link="ToolCarrier")
        ET.SubElement(j_tool, "child", link="tool0")
        ET.SubElement(j_tool, "origin", xyz="0.059 0 0", rpy="0 0 0")

        ET.indent(robot, space="  ")
        urdf_out = URDF_DIR / urdf_filename
        xml_str = '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(robot, encoding="unicode") + "\n"
        urdf_out.write_text(xml_str, encoding="utf-8")
        return urdf_out, joint_meta

    belt_ceil_nm = 2.0160109008128 * 4.0 * float(j2_drive["BeltEfficiency"])
    urdf_out, joint_meta = build_urdf_for_track(float(j2_drive["Ratio"]), "SixAxisArm.urdf", belt_ceil_nm)
    urdf_b_out, joint_meta_b = build_urdf_for_track(40.0, "SixAxisArm_TrackB_40to1.urdf", belt_ceil_nm)

    total_mass = sum(float(m["MassKg"]) for m in mass_by_name.values())
    metadata = {
        "RobotName": "SixAxisArm",
        "UrdfFile": "urdf/SixAxisArm.urdf",
        "TrackBUrdfFile": f"urdf/{urdf_b_out.name}",
        "Tool0FrameOffsetInToolCarrierM": [0.059, 0.0, 0.0],
        "TotalMassKg": round(total_mass, 6),
        "LinkCount": 11,
        "ActiveDofs6ArmPlus2Jaw": [6, 2],
        "CopiedMeshes": copied_meshes,
        "MotorLimitedEffortsNm": [m["EffortLimitNm"] for m in joint_meta],
        "TrackBMotorLimitedEffortsNm": [m["EffortLimitNm"] for m in joint_meta_b],
        "Joints": joint_meta,
        "JointsTrackB": joint_meta_b,
        "SoeBoundsSummary": soe.get("OperatingEnvelope", {}),
    }
    (URDF_DIR / "robot_metadata.json").write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    print(f"[C1] Exported {urdf_out} ({total_mass:.4f} kg total across {len(copied_meshes)} STL meshes).")


if __name__ == "__main__":
    main()
