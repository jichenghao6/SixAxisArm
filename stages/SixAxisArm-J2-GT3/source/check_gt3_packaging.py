"""Check GT3 CAD-based J2 packaging, workcell reach, belt capacity, and bearing/shaft loads."""

import json
import math
import sys
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties, fontManager
from matplotlib.patches import Circle, Rectangle
import numpy as np
from scipy.spatial import ConvexHull


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "source"
OUT = ROOT / "output"
INT = ROOT.parent / "SixAxisArm-Integrated"
sys.path.insert(0, str(INT / "source"))
from check_integration import frames, positions, values
from merge_groups import read_json, read_mesh


def unique_hull(triangles):
    vertices = np.unique(triangles.reshape(-1, 3), axis=0)
    return vertices[ConvexHull(vertices).vertices]


def drive_points(layout):
    pack = []
    removed = []
    for item in layout["Instances"]:
        if item["Name"] not in layout["AddedFit"]:
            continue
        mesh = read_mesh(SOURCE / "geometry" / (item["Part"] + ".stl"))
        rotation = np.array(item["Rotation"]).reshape(3, 3)
        vertices = unique_hull(mesh) @ rotation + np.array(item["Position"])
        pack.append(vertices)
        if item["Name"] in layout["RemovedWithDrive"]:
            removed.append(vertices)
    return np.concatenate(pack), np.concatenate(removed)


def in_module(poses, link_name, vertices, module_rotation, shoulder_offset):
    yaw, yaw_origin = poses["Turret"]
    link, location = poses[link_name]
    shoulder = yaw_origin + np.einsum("nij,j->ni", yaw, shoulder_offset)
    inverse = (yaw @ module_rotation).transpose(0, 2, 1)
    local_rotation = inverse @ link
    local_origin = np.einsum("nij,nj->ni", inverse, location - shoulder)
    return vertices @ local_rotation.transpose(0, 2, 1) + local_origin[:, None, :]


def checked_clearance(module, arm_layout, drive, angles, jaws, travel):
    pose = frames(arm_layout, angles, jaws)
    module_rotation = np.array(module["ModuleToArmRotation"])
    shoulder_offset = np.array(module["ShoulderOrigin"]) - np.array(module["YawOrigin"])
    groups = INT / "detail" / "group_mesh"
    files = {
        name: groups / (name + ".stl")
        for name in ("Forearm", "WristRoll", "WristPitch", "ToolCarrier", "JawLeft", "JawRight")
    }
    files["UpperArm"] = INT / "source" / "geometry" / "UpperArm_J2Interface.stl"
    mounted = INT / "source" / "geometry" / "j2" / "ArmAdapter.stl"
    landmarks = {link: unique_hull(read_mesh(path)) for link, path in files.items()}
    adapter = unique_hull(read_mesh(mounted)) @ module_rotation.T
    gt3_driven = unique_hull(read_mesh(SOURCE / "geometry" / "GT3_DrivenPulley64T.stl"))
    drives_min, drives_max = drive.min(axis=0), drive.max(axis=0)
    drives_min[1] -= travel
    drives_max[1] += travel
    results = {}
    for link, vertices in list(landmarks.items()) + [("J2Adapter", adapter), ("GT3_DrivenPulley64T", gt3_driven)]:
        target = "UpperArm" if link in ("J2Adapter", "GT3_DrivenPulley64T") else link
        local = in_module(pose, target, vertices, module_rotation, shoulder_offset)
        lower, upper = local.min(axis=1), local.max(axis=1)
        gaps = np.maximum(lower - drives_max, drives_min - upper).max(axis=1)
        if np.min(gaps) <= 0:
            raise RuntimeError(f"The GT3 drive envelope is not separable from {link} at all sampled poses.")
        results[link] = float(np.min(gaps) * 1000)
    return results


def belt_rating(layout):
    lb_in_to_nm = 0.112984829
    z1, z2, zb = layout["Specs"]["DriverTeeth"], layout["Specs"]["DrivenTeeth"], layout["Specs"]["BeltTeeth"]
    pitch = layout["Specs"]["BeltPitchMm"]
    center = layout["DriverCenterMm"]
    travel = layout["SlotTravelMm"]
    gap = (z2 - z1) * pitch / math.tau
    wraps = [180 - 2 * math.degrees(math.asin(gap / (center + delta))) for delta in (-travel, 0.0, travel)]
    teeth = [z1 * angle / 360.0 for angle in wraps]
    prior = read_json(INT / "output" / "j2-strength" / "j2_strength_and_drive.json")["Drive"]
    required = prior["GearheadDesignPeakOutputNm"]

    base_6mm_lb_in = 17.0  # Gates 3MGT 16T @ 20 rpm
    base_6mm_nm = base_6mm_lb_in * lb_in_to_nm
    width_factor_9mm = 1.64
    five_tooth_factor = 0.80
    before_length = base_6mm_nm * width_factor_9mm * five_tooth_factor
    length_factor_eng = 0.80
    length_factor_cat = 0.90
    rated_eng = before_length * length_factor_eng
    rated_cat = before_length * length_factor_cat

    return dict(
        Part=layout["Specs"]["BeltPart"],
        DriveTeeth=z1,
        DrivenTeeth=z2,
        BeltPitchMm=pitch,
        BeltTeeth=zb,
        BeltLengthMm=layout["Specs"]["BeltLengthMm"],
        BeltWidthMm=layout["Specs"]["BeltWidthMm"],
        CenterDistanceMm=center,
        ShiftFromLegacyHTDMm=center - layout["LegacyDriverCenterMm"],
        RatedPulleySpeedRangeRpm=[10, 20],
        SimulatedPulleyPeakRpm=prior["MotorPeakRpm"] / 5.0,
        NominalWrapDeg=wraps[1],
        WrapAcrossSlotDeg=wraps,
        TheoreticalMeshedTeeth=teeth,
        FullTeeth=math.floor(min(teeth)),
        Base6mmAt20RpmLbIn=base_6mm_lb_in,
        Base6mmAt20RpmNm=base_6mm_nm,
        WidthFactor9mm=width_factor_9mm,
        FiveToothFactor=five_tooth_factor,
        RatedBeforeLengthFactorNm=before_length,
        EngineeringLengthFactor=length_factor_eng,
        CatalogReferenceLengthFactor=length_factor_cat,
        CorrectedEngineeringTorque9mmNm=rated_eng,
        CorrectedCatalogRefTorque9mmNm=rated_cat,
        RequiredPreExistingDesignTorqueNm=required,
        AvailableToRequiredRatio=rated_eng / required,
        CatalogRefToRequiredRatio=rated_cat / required,
        Passes=rated_eng >= required,
        LegacyHTDReference=dict(
            Part="HTD 15T/60T 222-3M-9",
            CorrectedRatedTorque9mmNm=0.6937449276326398,
            AvailableToRequiredRatio=0.6937449276326398 / required,
            Passes=False,
        ),
        RatingScope="Gates PowerGrip GT3 3M catalog screen at 20 rpm (16T, 6 mm base scaled by 1.64 width and 0.80 5-tooth factors), "
                    "using a conservative 0.80 engineering length factor (catalog 231 mm ~0.90). Below 10 rpm, reversals, starts, "
                    "and actual belt tension require physical bench verification.",
        Catalog=layout["Specs"]["BeltCatalog"],
    )


def load_screen(layout):
    strength = read_json(INT / "output" / "j2-strength" / "j2_strength_and_drive.json")
    peak_joint = strength["MeasuredPeakJointTorqueNm"]
    design_joint = strength["LoadMultiplier"] * peak_joint
    design_input = strength["Drive"]["GearheadDesignPeakOutputNm"]
    r_driven_m = (layout["Specs"]["DrivenTeeth"] * layout["Specs"]["BeltPitchMm"] / math.tau) / 1000.0
    r_driver_m = (layout["Specs"]["DriverTeeth"] * layout["Specs"]["BeltPitchMm"] / math.tau) / 1000.0
    center_m = layout["DriverCenterMm"] / 1000.0
    alpha = math.asin((r_driven_m - r_driver_m) / center_m)
    delta_t = design_joint / r_driven_m
    span = (layout["FrontBearingCenterMm"] - layout["RearBearingCenterMm"]) / 1000.0
    arm = (layout["BeltPlaneMm"] - layout["FrontBearingCenterMm"]) / 1000.0
    diameter = 0.008
    area_moment = math.pi * diameter**4 / 64.0
    shear = 16.0 * design_input / (math.pi * diameter**3)

    cases = []
    for preload in (90.0, 110.0, 130.0):
        t_slack = preload - delta_t / 2.0
        t_tight = preload + delta_t / 2.0
        f_rad = math.hypot((t_tight + t_slack) * math.cos(alpha), delta_t * math.sin(alpha))
        near = f_rad * (1.0 + arm / span)
        far = f_rad * (arm / span)
        bending = f_rad * arm
        sigma = 32.0 * bending / (math.pi * diameter**3)
        defl = f_rad * arm**2 * (arm + span) / (3.0 * 205e9 * area_moment)
        cases.append(dict(
            PreloadPerSpanN=preload,
            PeakSpanDifferenceN=delta_t,
            MinimumSlackSpanN=t_slack,
            PeakTightSpanN=t_tight,
            PulleyRadialLoadN=f_rad,
            NearBearingRadialN=near,
            FarBearingRadialN=far,
            NSK688ADDStaticRatingRatio=710.0 / near,
            ShaftNominalCombinedStressMPa=math.hypot(sigma, math.sqrt(3.0) * shear) / 1e6,
            ShaftElasticPulleyDeflectionMm=1000.0 * defl,
        ))
    report = dict(
        BeltSpec=layout["Specs"]["BeltPart"],
        DesignJointTorqueNm=design_joint,
        DesignInputTorqueNm=design_input,
        DrivenPitchRadiusMm=r_driven_m * 1000.0,
        BearingCenterSpanMm=span * 1000.0,
        PulleyCantileverMm=arm * 1000.0,
        NSK688ADDStaticRadialRatingN=710.0,
        PreloadCases=cases,
        ModelScope="Rigid bearing supports and uniform 8 mm steel beam (E = 205 GPa). "
                   "Nominal static 2x pick-place load screen; excludes shoulder/keyway Kt, fits, and bearing fatigue life.",
    )
    (OUT / "gt3_load_screen.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def layout_plot(table, yaw, motor_world, service_world):
    font_name = "DejaVu Sans"
    for fp in (Path("C:/Windows/Fonts/msyh.ttc"), Path("/System/Library/Fonts/PingFang.ttc"), Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")):
        if fp.exists():
            fontManager.addfont(str(fp))
            font_name = FontProperties(fname=str(fp)).get_name()
            break
    plt.rcParams.update({"font.family": font_name, "axes.unicode_minus": False})
    fig, ax = plt.subplots(figsize=(8.9, 6), layout="constrained")
    ax.add_patch(Rectangle((table[0], table[2]), table[1] - table[0], table[3] - table[2],
                           facecolor="#edf3f6", edgecolor="#627583", label="仿真桌面"))
    ax.add_patch(Circle(yaw[:2], np.linalg.norm(motor_world[:, :2] - yaw[:2], axis=1).max(),
                        fill=False, ls="--", lw=1.15, color="#a9a1a0", label="绕 J1 的驱动包络外接圆"))
    for points, color, style, label in [(motor_world, "#235b81", "-", "GT3 驱动与接头零位包络"),
                                        (service_world, "#cc762c", "--", "后撤 35 mm 的拆装位置")]:
        xy = points[:, :2]
        indices = ConvexHull(xy).vertices
        hull = xy[np.r_[indices, indices[0]]]
        ax.plot(hull[:, 0], hull[:, 1], style, lw=2, color=color, label=label)
    ax.scatter(*yaw[:2], c="#26394c", s=25, zorder=7)
    ax.annotate("J1 轴", yaw[:2], xytext=(0.042, 0.02), color="#26394c", fontsize=10)
    ax.set(xlabel="世界 X（m）", ylabel="世界 Y（m）", title="J2 GT3 尾部驱动及拆装占用的工作台空间", aspect="equal")
    ax.legend(loc="upper right", frameon=True, fontsize=9)
    ax.grid(alpha=0.25, linestyle=":")
    fig.savefig(OUT / "gt3-workcell-envelope.png", dpi=161)
    plt.close(fig)


def main():
    layout = read_json(SOURCE / "gt3_layout.json")
    arm = read_json(INT / "arm-layout.json")
    module = read_json(INT / "source" / "integration-layout.json")
    points, removable = drive_points(layout)
    lo, hi = arm["Joints"][1]["LimitsDeg"]
    solo = np.zeros((hi - lo + 1, 6))
    solo[:, 1] = np.deg2rad(np.arange(lo, hi + 1))
    travel = layout["SlotTravelMm"] / 1000.0
    solo_clearance = checked_clearance(module, arm, points, solo, np.zeros((len(solo), 2)), travel)
    trace = positions(INT / "detail" / "sim" / "pick_place_trace.csv")
    motion = np.deg2rad(np.column_stack([values(trace, f"J{i}_deg") for i in range(1, 7)]))
    jaws = np.column_stack([values(trace, f"Jaw{i}Travel_m") for i in (1, 2)])
    trace_clearance = checked_clearance(module, arm, points, motion, jaws, travel)
    rotation = np.array(module["ModuleToArmRotation"])
    shoulder = np.array(module["ShoulderOrigin"])
    yaw = np.array(module["YawOrigin"])
    system = points @ rotation.T + shoulder
    service = (removable - np.array([0.0, 0.0, 0.035])) @ rotation.T + shoulder
    table = [-0.15, 0.55, -0.17, 0.41]
    ymin = float(system[:, 1].min())
    min_z = float(system[:, 2].min() - travel)
    if min_z <= 0:
        raise RuntimeError("The GT3 packaged drive overlaps the work surface.")
    radius = float(np.linalg.norm(system[:, :2] - yaw[:2], axis=1).max())
    belt = belt_rating(layout)
    load_screen(layout)
    report = dict(
        ShoulderSweepDeg=[lo, hi],
        ShoulderSweepSamples=len(solo),
        PickPlaceTrajectorySamples=len(trace),
        MinimumSweepSeparatingGapMm=min(solo_clearance.values()),
        MinimumTraceSeparatingGapMm=min(trace_clearance.values()),
        SoloClearanceByGroupMm=solo_clearance,
        ReplayClearanceByGroupMm=trace_clearance,
        MinDriveHeightAboveTableAcrossSlotMm=1000.0 * min_z,
        ZeroYawDriveRearOverhangMm=1000.0 * max(0.0, table[2] - ymin),
        ZeroYawRetreatRearOverhangMm=1000.0 * max(0.0, table[2] - float(service[:, 1].min())),
        PlanarKeepOutRadiusFromJ1Mm=1000.0 * radius,
        CheckScope="AABB separating gaps in the J2 module frame, using actual GT3 CAD tessellation. "
                   "Covers full J2 travel and the 891-pose pick-place trajectory.",
        Belt=belt,
        VendorDimensions=layout["Specs"],
    )
    (OUT / "gt3_packaging_and_belt.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    layout_plot(table, yaw, system, service)
    print(
        f"GT3 sweep min gap {min(solo_clearance.values()):.2f} mm, trace min gap {min(trace_clearance.values()):.2f} mm; "
        f"GT3 rated {belt['CorrectedEngineeringTorque9mmNm']:.3f} vs {belt['RequiredPreExistingDesignTorqueNm']:.3f} N m "
        f"({belt['AvailableToRequiredRatio']:.2f}x, Passes={belt['Passes']})."
    )


if __name__ == "__main__":
    main()
