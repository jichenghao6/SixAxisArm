"""Import the GT3 packaged drive's CAD geometry and physically separate rotor inertia."""

import copy
import json
import shutil
import sys
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parents[1]
INT = ROOT.parent / "SixAxisArm-Integrated"
GT3 = ROOT.parent / "SixAxisArm-J2-GT3"
J345 = ROOT.parent / "SixAxisArm-J3J4J5-Drives"
J16G = ROOT.parent / "SixAxisArm-J1J6Grip-Drives"
PACK = ROOT.parent / "SixAxisArm-J2-DriveLayout"
SUPPORT = ROOT.parent / "SixAxisArm-J2-InputSupport"
SHOULDER = ROOT.parent / "SixAxisArm-J2"
DETAIL = ROOT / "detail"
sys.path.insert(0, str(INT / "source"))
from merge_groups import installed_module_meshes, mass_component, merge_mass, read_json, read_mesh, write_mesh


def mass_by_name(file):
    return {item["Name"]: item for item in read_json(file)}


def with_mass(item, mass):
    record = copy.deepcopy(item)
    factor = mass / record["MassKg"]
    record["MassKg"] = mass
    record["InertiaKgM2"] = (np.asarray(record["InertiaKgM2"]) * factor).tolist()
    return record


REPLACED_TURRET = {
    "StationaryFrame", "MotorPlate", "TimingBelt",
    "MotorStay_1", "MotorStay_2", "MotorStay_3", "MotorStay_4",
    "MotorStayBolt_1", "MotorStayBolt_2", "MotorStayBolt_3", "MotorStayBolt_4",
}


def is_removed_turret(name):
    return (
        name in ("GearmotorEnvelope", "GearmotorSpindle", "DriverPulley")
        or name.startswith("ServoBolt_")
        or name in REPLACED_TURRET
    )


def main():
    legacy = read_json(INT / "source" / "j2-layout.json")
    install = read_json(INT / "source" / "integration-layout.json")
    package = read_json(GT3 / "source" / "gt3_layout.json")
    catalog = read_json(GT3 / "output" / "gt3_packaging_and_belt.json")
    arm_masses = mass_by_name(INT / "detail" / "rigid-group-mass.json")
    old_parts = mass_by_name(SHOULDER / "output" / "CAD_mass_properties.json")
    new_parts = mass_by_name(SUPPORT / "output" / "input_support_cad_mass.json")
    new_parts.update(mass_by_name(PACK / "output" / "packaged_drive_cad_mass.json"))
    new_parts.update(mass_by_name(GT3 / "output" / "gt3_cad_mass.json"))

    motor_names = ("Stepper17E1KBK05_07", "Brake24V_0p5Nm", "EncoderRearHousing")
    old_estimate = sum(new_parts[name]["MassKg"] for name in motor_names)
    for name in motor_names:
        new_parts[name] = with_mass(new_parts[name], new_parts[name]["MassKg"] * 0.760 / old_estimate)
    assumed_gear_total = 0.38
    new_parts["MGL17G5_Housing"] = with_mass(
        new_parts["MGL17G5_Housing"], assumed_gear_total - new_parts["MGL17G5_Output"]["MassKg"]
    )
    new_parts["Bearing688Envelope"] = with_mass(new_parts["Bearing688Envelope"], 0.00402)

    rotation = np.asarray(install["ModuleToArmRotation"])
    yaw = np.asarray(install["YawOrigin"])
    shoulder = np.asarray(install["ShoulderOrigin"])
    origins = {"Turret": yaw, "UpperArm": shoulder}

    mass_terms = [mass_component(arm_masses["Turret"], np.eye(3), np.zeros(3))]
    for item in legacy["Instances"]:
        if not is_removed_turret(item["Name"]):
            continue
        record = old_parts[item["Part"]]
        basis = rotation @ np.asarray(item["Rotation"]).reshape(3, 3).T
        origin = shoulder - yaw + rotation @ np.asarray(item["Position"])
        mass_terms.append(mass_component(with_mass(record, -record["MassKg"]), basis, origin))

    turret_meshes = [
        solid for name, group, solid in installed_module_meshes(legacy, origins)
        if group == "Turret" and not is_removed_turret(name)
    ]
    for item in install["NewInstances"]:
        if item["Group"] != "Turret":
            continue
        transform = np.asarray(item["Transform"])
        solid = read_mesh(INT / "source" / "geometry" / (item["Name"] + ".stl"))
        turret_meshes.append(solid @ transform[:9].reshape(3, 3) + transform[9:12] - yaw)

    turret_gt3_names = set(package["AddedFit"]) | REPLACED_TURRET
    rotor_names = {
        "SupportedInput", "KeyedDriver16T", "PulleyKey2x2", "PulleySpacer", "CouplerSpacer",
        "AxialWasher", "LowHeadM4", "OldhamDrivenHub", "OldhamCrossDisk", "OldhamDrivingHub",
        "ReducerOutputGauge", "HubClamp_1", "HubClamp_2",
    }
    cable_reserves = {"HarnessBend", "PigtailPlug"}
    cog_axis = np.asarray(next(item["Position"] for item in package["Instances"] if item["Name"] == "SupportedInput"))
    rotor_j = 0.0
    new_mass = 0.0
    for item in package["Instances"]:
        name, part = item["Name"], item["Part"]
        if name not in turret_gt3_names:
            continue
        local_rotation = np.asarray(item["Rotation"]).reshape(3, 3).T
        local_offset = np.asarray(item["Position"])
        basis = rotation @ local_rotation
        offset = shoulder - yaw + rotation @ local_offset
        solid = read_mesh(GT3 / "source" / "geometry" / (part + ".stl"))
        turret_meshes.append(solid @ basis.T + offset)
        if name in cable_reserves:
            continue
        terms = mass_component(new_parts[part], basis, offset)
        mass_terms.append(terms)
        if name in package["AddedFit"]:
            new_mass += terms[0]
        if name in rotor_names:
            m, c, inertia = mass_component(new_parts[part], local_rotation, local_offset)
            delta = c - cog_axis
            rotor_j += inertia[2, 2] + m * np.dot(delta[:2], delta[:2])

    # Load J1, J6, and Gripper real drive CAD parts & scale commercial motor/gearbox masses to datasheets
    j16g_layout = read_json(J16G / "source" / "j16g_layout.json")
    j16g_parts = mass_by_name(J16G / "output" / "j16g_cad_mass.json")
    raw_j1_mg = j16g_parts["J1_PG19_Gearbox"]["MassKg"] + j16g_parts["J1_14HS13_Motor"]["MassKg"]
    scale_j1 = 0.320 / raw_j1_mg
    j16g_parts["J1_PG19_Gearbox"] = with_mass(j16g_parts["J1_PG19_Gearbox"], j16g_parts["J1_PG19_Gearbox"]["MassKg"] * scale_j1)
    j16g_parts["J1_14HS13_Motor"] = with_mass(j16g_parts["J1_14HS13_Motor"], j16g_parts["J1_14HS13_Motor"]["MassKg"] * scale_j1)
    j16g_parts["J1_RearEncoder"] = with_mass(j16g_parts["J1_RearEncoder"], 0.025)
    j16g_parts["J6_8HS15_Motor"] = with_mass(j16g_parts["J6_8HS15_Motor"], 0.080)
    j16g_parts["J6_RearEncoder"] = with_mass(j16g_parts["J6_RearEncoder"], 0.010)
    j16g_parts["Gripper_11HS12_Motor"] = with_mass(j16g_parts["Gripper_11HS12_Motor"], 0.110)
    j16g_parts["Gripper_RearEncoder"] = with_mass(j16g_parts["Gripper_RearEncoder"], 0.015)

    arm_layout = read_json(REPO / "arm-layout.json")
    link_origins = {l["Name"]: np.asarray(l["Origin"], dtype=float) for l in arm_layout["Links"]}
    link_origins["JawLeft"] = link_origins["ToolCarrier"] + np.asarray(arm_layout["Fingers"][0], dtype=float)
    link_origins["JawRight"] = link_origins["ToolCarrier"] + np.asarray(arm_layout["Fingers"][1], dtype=float)

    j16g_host_origin = {
        "J1_Base_Drive.SLDASM": link_origins["Base"],
        "J6_Wrist_Drive.SLDASM": link_origins["WristPitch"],
        "Gripper_LeadScrew_Drive.SLDASM": link_origins["ToolCarrier"],
    }
    j16g_groups = ("Base", "Turret", "WristPitch", "ToolCarrier", "JawLeft", "JawRight")
    j16g_terms_by_group = {g: [] for g in j16g_groups}
    j16g_meshes_by_group = {g: [] for g in j16g_groups}
    for sub in j16g_layout["Subassemblies"]:
        host_orig = j16g_host_origin[sub["File"]]
        for item in sub["Instances"]:
            grp = item["Group"]
            part = item["Part"]
            rot = np.asarray(item["Rotation"]).reshape(3, 3).T
            offset = host_orig + np.asarray(item["Position"]) - link_origins[grp]
            j16g_terms_by_group[grp].append(mass_component(j16g_parts[part], rot, offset))
            solid = read_mesh(J16G / "source" / "geometry" / f"{part}.stl")
            j16g_meshes_by_group[grp].append(solid @ rot.T + offset)

    # Append J1 Turret-side bevel gear & pivot shaft into Turret group
    mass_terms.extend(j16g_terms_by_group["Turret"])
    turret_meshes.extend(j16g_meshes_by_group["Turret"])
    arm_masses["Turret"] = merge_mass("Turret", mass_terms)

    # Update UpperArm: remove reflected belt-stage I_yy, swap 60T HTD DrivenPulley -> 64T GT3 DrivenPulley,
    # swap UpperArm_J2Interface -> relieved UpperArm_J3Interface, and mount real J3 drive + brake + encoder.
    old_ref = read_json(INT / "output" / "integrated_mass_summary.json")["ReflectedBeltStageInertiaKgM2"]
    upper = arm_masses["UpperArm"]
    matrix = np.asarray(upper["InertiaKgM2"]).reshape(3, 3)
    matrix[1, 1] -= old_ref
    upper["InertiaKgM2"] = matrix.ravel().tolist()
    old_driven_item = next(item for item in legacy["Instances"] if item["Name"] == "DrivenPulley")
    old_driven_rot = rotation @ np.asarray(old_driven_item["Rotation"]).reshape(3, 3).T
    old_driven_off = rotation @ np.asarray(old_driven_item["Position"])
    old_driven_mass = old_parts[old_driven_item["Part"]]
    iface_masses = mass_by_name(INT / "source" / "geometry" / "interface-mass.json")
    old_ua_iface = iface_masses["UpperArm_J2Interface"]

    j345_layout = read_json(J345 / "source" / "j345_layout.json")
    j345_parts = mass_by_name(J345 / "output" / "j345_cad_mass.json")
    # Apply commercial vendor datasheet masses proportionally to each motor+gearbox, brake, and encoder subassembly.
    for gear_name, motor_name, combined_kg, brake_name, brake_kg, enc_name, enc_kg in [
        ("J3_PG14_Gearbox", "J3_14HS20_Motor", 0.400, "J3_SWB004_Brake", 0.140, "J3_RearEncoder", 0.015),
        ("J4_PG5_Gearbox", "J4_11HS12_Motor", 0.120, "J4_SWB003_Brake", 0.060, "J4_RearEncoder", 0.010),
        ("J5_PG27_Gearbox", "J5_11HS12_Motor", 0.150, "J5_SWB003_Brake", 0.060, "J5_RearEncoder", 0.010),
    ]:
        raw_mg = j345_parts[gear_name]["MassKg"] + j345_parts[motor_name]["MassKg"]
        scale_mg = combined_kg / raw_mg
        j345_parts[gear_name] = with_mass(j345_parts[gear_name], j345_parts[gear_name]["MassKg"] * scale_mg)
        j345_parts[motor_name] = with_mass(j345_parts[motor_name], j345_parts[motor_name]["MassKg"] * scale_mg)
        j345_parts[brake_name] = with_mass(j345_parts[brake_name], brake_kg)
        j345_parts[enc_name] = with_mass(j345_parts[enc_name], enc_kg)

    sub_host_origin = {
        "J3_Elbow_Drive.SLDASM": link_origins["UpperArm"],
        "J4_Forearm_Drive.SLDASM": link_origins["Forearm"],
        "J5_Wrist_Drive.SLDASM": link_origins["WristRoll"],
    }

    j345_terms_by_group = {"UpperArm": [], "Forearm": [], "WristRoll": [], "WristPitch": []}
    j345_meshes_by_group = {"UpperArm": [], "Forearm": [], "WristRoll": [], "WristPitch": []}
    for sub in j345_layout["Subassemblies"]:
        host_orig = sub_host_origin[sub["File"]]
        for item in sub["Instances"]:
            grp = item["Group"]
            part = item["Part"]
            rot = np.asarray(item["Rotation"]).reshape(3, 3).T
            offset = host_orig + np.asarray(item["Position"]) - link_origins[grp]
            j345_terms_by_group[grp].append(mass_component(j345_parts[part], rot, offset))
            solid = read_mesh(J345 / "source" / "geometry" / f"{part}.stl")
            j345_meshes_by_group[grp].append(solid @ rot.T + offset)

    upper_terms = [
        mass_component(upper, np.eye(3), np.zeros(3)),
        mass_component(with_mass(old_driven_mass, -old_driven_mass["MassKg"]), old_driven_rot, old_driven_off),
        mass_component(new_parts["GT3_DrivenPulley64T"], old_driven_rot, old_driven_off),
        mass_component(with_mass(old_ua_iface, -old_ua_iface["MassKg"]), np.eye(3), np.zeros(3)),
        *j345_terms_by_group["UpperArm"],
    ]
    arm_masses["UpperArm"] = merge_mass("UpperArm", upper_terms)

    upper_meshes = [
        solid for name, group, solid in installed_module_meshes(legacy, origins)
        if group == "UpperArm" and name != "DrivenPulley"
    ]
    for item in install["NewInstances"]:
        if item["Group"] != "UpperArm" or item["Name"] == "UpperArm_J2Interface":
            continue
        transform = np.asarray(item["Transform"])
        solid = read_mesh(INT / "source" / "geometry" / (item["Name"] + ".stl"))
        upper_meshes.append(solid @ transform[:9].reshape(3, 3) + transform[9:12] - shoulder)
    gt3_driven_solid = read_mesh(GT3 / "source" / "geometry" / "GT3_DrivenPulley64T.stl")
    upper_meshes.append(gt3_driven_solid @ old_driven_rot.T + old_driven_off)
    upper_meshes.extend(j345_meshes_by_group["UpperArm"])

    # Rebuild Forearm from retained ElbowCover/Plug/Screws + new Forearm_J4Housing + J3 coupler + J4 drive
    legacy_instances = read_json(INT / "source" / "legacy-instances.json")
    root_part_masses = mass_by_name(REPO / "detail" / "part-mass.json")
    forearm_terms = list(j345_terms_by_group["Forearm"])
    forearm_meshes = list(j345_meshes_by_group["Forearm"])
    forearm_origin = link_origins["Forearm"]
    for item in legacy_instances:
        if item["Group"] != "Forearm":
            continue
        if item["Name"] in ("Forearm", "ForearmSidePanel") or item["Name"].startswith("ForearmPanelScrew"):
            continue
        tf = np.asarray(item["Transform"], dtype=float)
        rot = tf[:9].reshape(3, 3).T
        offset = tf[9:12] - forearm_origin
        forearm_terms.append(mass_component(root_part_masses[item["Part"]], rot, offset))
        solid = read_mesh(REPO / "detail" / "meshes" / f"{item['Part']}.stl")
        forearm_meshes.append(solid @ rot.T + offset)
    arm_masses["Forearm"] = merge_mass("Forearm", forearm_terms)

    # Rebuild WristRoll from WristRoll_J5Housing + J4 coupler + J5 drive
    arm_masses["WristRoll"] = merge_mass("WristRoll", j345_terms_by_group["WristRoll"])
    wrist_roll_meshes = list(j345_meshes_by_group["WristRoll"])

    # Helper to gather retained legacy instances for a given rigid group
    def retained_group(group_name, skip_names):
        terms, meshes = [], []
        g_orig = link_origins[group_name]
        for item in legacy_instances:
            if item["Group"] != group_name or item["Name"] in skip_names:
                continue
            tf = np.asarray(item["Transform"], dtype=float)
            rot = tf[:9].reshape(3, 3).T
            offset = tf[9:12] - g_orig
            terms.append(mass_component(root_part_masses[item["Part"]], rot, offset))
            solid = read_mesh(REPO / "detail" / "meshes" / f"{item['Part']}.stl")
            meshes.append(solid @ rot.T + offset)
        return terms, meshes

    # Rebuild Base from Base_J1Housing + J1 drive + retained FootWasher1..4, FootAnchor1..4, YawDustSeal
    base_ret_terms, base_ret_meshes = retained_group("Base", {"Base"})
    arm_masses["Base"] = merge_mass("Base", base_ret_terms + j16g_terms_by_group["Base"])
    base_meshes = base_ret_meshes + j16g_meshes_by_group["Base"]

    # Rebuild WristPitch from WristPitch_J6Housing + J6 drive + retained WristCover/Plug/Screws + J5_OutputCoupler
    wp_ret_terms, wp_ret_meshes = retained_group("WristPitch", {"WristPitch"})
    arm_masses["WristPitch"] = merge_mass(
        "WristPitch",
        wp_ret_terms + j345_terms_by_group["WristPitch"] + j16g_terms_by_group["WristPitch"],
    )
    wrist_pitch_meshes = wp_ret_meshes + j345_meshes_by_group["WristPitch"] + j16g_meshes_by_group["WristPitch"]

    # Rebuild ToolCarrier from ToolCarrier_J6Yoke + J6_OutputShaft + Gripper drive + retained cheeks/rods/stops
    tc_skip = {"ToolCarrier", "OpposedLeadScrew", "MotorCoupling", "GripperServo"}
    tc_ret_terms, tc_ret_meshes = retained_group("ToolCarrier", tc_skip)
    arm_masses["ToolCarrier"] = merge_mass("ToolCarrier", tc_ret_terms + j16g_terms_by_group["ToolCarrier"])
    tool_carrier_meshes = tc_ret_meshes + j16g_meshes_by_group["ToolCarrier"]

    # Rebuild JawLeft and JawRight by appending Gripper_Tr8_Nut_L / R
    jl_ret_terms, jl_ret_meshes = retained_group("JawLeft", set())
    arm_masses["JawLeft"] = merge_mass("JawLeft", jl_ret_terms + j16g_terms_by_group["JawLeft"])
    jaw_left_meshes = jl_ret_meshes + j16g_meshes_by_group["JawLeft"]

    jr_ret_terms, jr_ret_meshes = retained_group("JawRight", set())
    arm_masses["JawRight"] = merge_mass("JawRight", jr_ret_terms + j16g_terms_by_group["JawRight"])
    jaw_right_meshes = jr_ret_meshes + j16g_meshes_by_group["JawRight"]

    for group in arm_masses.values():
        eig = np.linalg.eigvalsh(np.asarray(group["InertiaKgM2"]).reshape(3, 3))
        assert eig[0] > 0 and eig[2] < eig[0] + eig[1], group["Name"]

    write_mesh(DETAIL / "group_mesh" / "Base.stl", np.concatenate(base_meshes))
    write_mesh(DETAIL / "group_mesh" / "Turret.stl", np.concatenate(turret_meshes))
    write_mesh(DETAIL / "group_mesh" / "UpperArm.stl", np.concatenate(upper_meshes))
    write_mesh(DETAIL / "group_mesh" / "Forearm.stl", np.concatenate(forearm_meshes))
    write_mesh(DETAIL / "group_mesh" / "WristRoll.stl", np.concatenate(wrist_roll_meshes))
    write_mesh(DETAIL / "group_mesh" / "WristPitch.stl", np.concatenate(wrist_pitch_meshes))
    write_mesh(DETAIL / "group_mesh" / "ToolCarrier.stl", np.concatenate(tool_carrier_meshes))
    write_mesh(DETAIL / "group_mesh" / "JawLeft.stl", np.concatenate(jaw_left_meshes))
    write_mesh(DETAIL / "group_mesh" / "JawRight.stl", np.concatenate(jaw_right_meshes))
    rebuilt_stls = {"Base.stl", "Turret.stl", "UpperArm.stl", "Forearm.stl", "WristRoll.stl", "WristPitch.stl", "ToolCarrier.stl", "JawLeft.stl", "JawRight.stl"}
    for file in (INT / "detail" / "group_mesh").glob("*.stl"):
        if file.name not in rebuilt_stls:
            shutil.copy2(file, DETAIL / "group_mesh" / file.name)
    (DETAIL / "rigid-group-mass.json").write_text(json.dumps(list(arm_masses.values()), indent=2) + "\n", encoding="utf-8")
    shutil.copy2(INT / "arm-layout.json", ROOT / "arm-layout.json")
    for name in ("build_pick_place.m", "create_arm_robot.m", "plan_pick_place.m"):
        shutil.copy2(INT / "sim" / name, ROOT / "sim" / name)
    source = ROOT / "sim" / "build_pick_place.m"
    source.write_text(
        source.read_text(encoding="utf-8-sig").replace(
            "model = 'SixAxisPickPlace_IntegratedJ2';", "model = 'SixAxisPickPlace_J2Powered';"
        ),
        encoding="utf-8",
    )

    belt = catalog["Belt"]
    belt_eta = 0.95
    gear_eta = 0.90
    belt_ratio = 4
    total_ratio = 20
    motor_j = 1.1e-5
    gear_j = 3e-6
    added_gt3 = 64 * 0.003 / (2 * np.pi)
    belt_j = new_parts["GT3_TimingBelt231"]["MassKg"] * added_gt3**2
    equivalent = (motor_j + gear_j) * total_ratio**2 + rotor_j * belt_ratio**2 + belt_j
    params = dict(
        MotorModel="17E1KBK05-07",
        GearheadModel="MGL17-G5",
        BeltSystem="Gates 231-3MGT3-9 (16T/64T, 77T, 9 mm)",
        CadMatchesGT3=True,
        CenterDistanceMm=belt["CenterDistanceMm"],
        MotorMassKg=0.760,
        GearheadEnvelopeMassEstimateKg=assumed_gear_total,
        AddedDriveAssemblyMassKg=new_mass,
        J1RotatingGroupMassKg=arm_masses["Turret"]["MassKg"],
        J1RotatingGroupCenterM=arm_masses["Turret"]["CenterM"],
        J1RotatingGroupInertiaKgM2=arm_masses["Turret"]["InertiaKgM2"],
        UpperArmGroupMassKg=arm_masses["UpperArm"]["MassKg"],
        UpperArmGroupInertiaKgM2=arm_masses["UpperArm"]["InertiaKgM2"],
        Ratio=total_ratio,
        BeltRatio=belt_ratio,
        GearEfficiency=gear_eta,
        BeltEfficiency=belt_eta,
        MotorRotorInertiaKgM2=motor_j,
        GearInputInertiaAssumedKgM2=gear_j,
        InputCartridgeRotorInertiaKgM2=rotor_j,
        PhysicalOutputReflectedInertiaKgM2=equivalent,
        OldReflectedInertiaRemovedFromCadKgM2=old_ref,
        ControllerSampleTimeS=0.002,
        CurrentLoopTimeConstantEstimateS=0.012,
        MotorPeakCommandLimitNm=0.35,
        MotorContinuousScreenNm=0.20,
        MotorCurveSpeedsRpm=[0, 100, 300, 600, 900, 1200, 1500, 1650],
        MotorCurvePulloutNm=[0.47, 0.47, 0.45, 0.32, 0.205, 0.07, 0.032, 0],
        MotorCurveDerate=0.80,
        BeltPulleyTorqueHTDNm=belt["LegacyHTDReference"]["CorrectedRatedTorque9mmNm"],
        BeltPulleyTorqueGT3EngineeringNm=belt["CorrectedEngineeringTorque9mmNm"],
        GT3LengthFactorAssumption=belt["EngineeringLengthFactor"],
        MotorPowerOffBrakeRatedNm=0.50,
        BrakeResponseDelayS=0.050,
        BrakeEquivalentStiffnessNmPerRad=460,
        BrakeEquivalentDampingNmPerRadS=5,
        FrictionBreakawayNm=0.20,
        FrictionCoulombNm=0.16,
        FrictionBreakawaySpeedRadS=0.025,
        FrictionViscousNmPerRadS=0.035,
        MotorSource=catalog["VendorDimensions"]["MotorSource"],
        GearSource=catalog["VendorDimensions"]["GearSource"],
        MotorCurveSource="https://www.oyostepper.com/images/upload/File/17E1KBK05-07_Torque_Curve.pdf",
        Assumptions=[
            "Motor assembly mass uses the English vendor listing (0.76 kg). Its French listing says 0.50 kg; verify before hardware release.",
            "Pull-out points are approximate chart readings at 24 V / 2 A. Below 100 rpm the first curve point is held.",
            "Gear case mass is an engineering estimate. Simplified harness envelopes have no assigned mass.",
            "The motor and gearbox input inertias, 16T GT3 independent input shaft, and 231-3MGT3-9 belt are lumped into equivalent output rotational inertia.",
            "The 16T/64T GT3 sprockets, 231-3MGT3-9 belt, shifted 50.168 mm input carrier, and widened standoffs are built and interference-verified in native SolidWorks CAD (SixAxisArm-J2-GT3).",
            "Friction, brake equivalent stiffness/damping and closed-loop torque reaction time are estimates.",
        ],
    )
    (ROOT / "output" / "drive_parameters.json").write_text(json.dumps(params, indent=2) + "\n", encoding="utf-8")
    print(
        f"Rotating turret mass {params['J1RotatingGroupMassKg']:.4f} kg; "
        f"UpperArm mass {params['UpperArmGroupMassKg']:.4f} kg; "
        f"equivalent J2 inertia {equivalent:.6g} kg m^2."
    )


if __name__ == "__main__":
    main()
