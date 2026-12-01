"""Generate the J2 Gates GT3 (16T/64T, 231-3MGT3-9) native CAD layout."""

import copy
import json
import math
import shutil
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parents[1]
rel = lambda p: Path(p).resolve().relative_to(REPO).as_posix()
res = lambda p: Path(p) if Path(p).is_absolute() else (REPO / p)
SOURCE = ROOT / "source"
CAD = ROOT / "CAD"
PACK = ROOT.parent / "SixAxisArm-J2-DriveLayout"
SUPPORT = ROOT.parent / "SixAxisArm-J2-InputSupport"
SHOULDER = ROOT.parent / "SixAxisArm-J2"
INTEGRATED = ROOT.parent / "SixAxisArm-Integrated"

for folder in (CAD / "arm-parts", SOURCE / "geometry", ROOT / "output"):
    folder.mkdir(parents=True, exist_ok=True)

PITCH = 3.0
DRIVER_TEETH = 16
DRIVEN_TEETH = 64
BELT_TEETH = 77
BELT_LENGTH_MM = BELT_TEETH * PITCH  # 231.0 mm (Gates 231-3MGT3-9)
BELT_WIDTH_MM = 9.0
GROOVE_WIDTH_MM = 9.15
FLANGE_THICKNESS_MM = 0.90
TOOTH_BODY_WIDTH_MM = 9.30  # Overlaps flanges by 0.075 mm each side for single-solid merge
BELT_Z_MM = -55.5

# Gates 3MGT3 profile parameters: pitch line differential 0.381 mm, tooth height 1.14 mm, total belt height 2.40 mm.
PLD_MM = 0.381
TOOTH_HEIGHT_MM = 1.14
BELT_HEIGHT_MM = 2.40
BELT_BACK_ABOVE_PITCH_MM = BELT_HEIGHT_MM - TOOTH_HEIGHT_MM - PLD_MM  # 0.879 mm

R_DRIVER = DRIVER_TEETH * PITCH / math.tau
R_DRIVEN = DRIVEN_TEETH * PITCH / math.tau


def gt3_center_distance():
    lo, hi = R_DRIVEN - R_DRIVER + 1e-6, 100.0
    for _ in range(80):
        c = (lo + hi) / 2
        alpha = math.asin((R_DRIVEN - R_DRIVER) / c)
        length = 2 * math.sqrt(c**2 - (R_DRIVEN - R_DRIVER) ** 2) + math.pi * (R_DRIVEN + R_DRIVER) + 2 * (R_DRIVEN - R_DRIVER) * alpha
        if length < BELT_LENGTH_MM:
            lo = c
        else:
            hi = c
    return (lo + hi) / 2


C_GT3 = gt3_center_distance()
ALPHA_GT3 = math.asin((R_DRIVEN - R_DRIVER) / C_GT3)

# Standoffs moved outward from (+/-25.5, C_old +/- 21.0) to (+/-29.0, C_gt3 +/- 20.5) to clear the 64T belt/flange.
STAY_X_MM = 29.0
STAY_DY_MM = 20.5

ALUMINUM = [0.67, 0.72, 0.76]
ORANGE = [0.91, 0.30, 0.065]
DARK = [0.15, 0.20, 0.25]
BLACK = [0.10, 0.12, 0.15]


def mm(values):
    return [round(v / 1000.0, 12) for v in values]


def shape(name, kind, center, size, axis=2, radius=0.0, holes=(), contours=()):
    return dict(
        Name=name,
        Kind=kind,
        Center=mm(center),
        Size=mm(size),
        Axis=axis,
        Radius=radius / 1000.0,
        Holes=[dict(Center=mm(p), Radius=rad / 1000.0) for p, rad in holes],
        Contours=[[mm(p) for p in loop] for loop in contours],
    )


def annulus(name, center, outer, depth, bore, holes=()):
    return shape(name, "Tube", center, (outer, depth, bore), holes=holes)


def plate(name, center, size, radius, holes=(), axis=2):
    return shape(name, "RoundRect", center, size, axis=axis, radius=radius, holes=holes)


def poly(name, center, depth, loops, axis=2, holes=()):
    return shape(name, "Profile", center, (0.0, depth), axis=axis, holes=holes, contours=loops)


def block(name, kind, lower, upper, holes=()):
    return shape(
        name,
        kind,
        tuple((a + b) / 2 for a, b in zip(lower, upper)),
        tuple(b - a for a, b in zip(lower, upper)),
        holes=holes,
    )


def arc_points(x, y, radius, start, end, count=10):
    return [
        (x + radius * math.cos(start + (end - start) * i / count),
         y + radius * math.sin(start + (end - start) * i / count), 0.0)
        for i in range(count + 1)
    ]


def gt3_teeth(r_pitch, count):
    points = []
    root_drop = -(PLD_MM + TOOTH_HEIGHT_MM)  # -1.521 mm
    tip_drop = -PLD_MM  # -0.381 mm
    for index in range(count):
        for phase, rise in [(0.0, root_drop), (0.18, root_drop), (0.34, tip_drop), (0.66, tip_drop), (0.82, root_drop)]:
            angle = (index + phase) * math.tau / count
            points.append(((r_pitch + rise) * math.cos(angle), (r_pitch + rise) * math.sin(angle), 0.0))
    return points


def belt_loop(delta):
    points = []
    for radius, center, start, end, n in [
        (R_DRIVEN + delta, 0.0, math.pi - ALPHA_GT3, 2 * math.pi + ALPHA_GT3, 52),
        (R_DRIVER + delta, C_GT3, ALPHA_GT3, math.pi - ALPHA_GT3, 32),
    ]:
        for index in range(n + 1):
            t = start + (end - start) * index / n
            points.append((radius * math.cos(t), center + radius * math.sin(t), 0.0))
    return points


def bolt_pattern(bolt_radius, count, hole_radius, phase=0.0):
    return [
        ((bolt_radius * math.cos(phase + i * math.tau / count),
          bolt_radius * math.sin(phase + i * math.tau / count), 0.0), hole_radius)
        for i in range(count)
    ]


def main():
    pack = json.loads((PACK / "source" / "drive_layout.json").read_text(encoding="utf-8-sig"))
    legacy_j2 = json.loads((SHOULDER / "source" / "j2-layout.json").read_text(encoding="utf-8-sig"))
    machine = json.loads((INTEGRATED / "source" / "integration-layout.json").read_text(encoding="utf-8-sig"))

    c_old_mm = 1000.0 * next(item["Position"][1] for item in pack["Instances"] if item["Name"] == "KeyedDriver15T")
    delta_c_mm = C_GT3 - c_old_mm
    delta_c_m = delta_c_mm / 1000.0

    standoff_holes = [((x, C_GT3 + dy, 0.0), 2.20) for x in (-STAY_X_MM, STAY_X_MM) for dy in (-STAY_DY_MM, STAY_DY_MM)]
    cartridge_holes = bolt_pattern(29.0, 4, 2.25, math.pi / 4)
    stay_holes = [((-35.0, -23.0, 0.0), 2.20), ((35.0, -23.0, 0.0), 2.20)]

    motor_holes = [((x, y, 0.0), 1.70) for x in (-15.5, 15.5) for y in (-15.5, 15.5)]
    motor_plane_holes = [((p[0], p[1] + C_GT3, 0.0), h) for p, h in motor_holes]
    corners = [(STAY_X_MM, C_GT3 + 22.5), (-STAY_X_MM, C_GT3 + 22.5),
               (-STAY_X_MM, C_GT3 - 22.5), (STAY_X_MM, C_GT3 - 22.5)]
    outer_loop = []
    for quadrant, (x, y) in enumerate(corners):
        outer_loop += arc_points(x, y, 6.0, quadrant * math.pi / 2, (quadrant + 1) * math.pi / 2)
    plate_loops = [outer_loop]
    for (x, y, _), radius in motor_plane_holes:
        upper = arc_points(x, y + 1.6, radius, 0.0, math.pi)
        lower = arc_points(x, y - 1.6, radius, math.pi, 2 * math.pi)
        plate_loops.append(upper + lower)

    back_flange_z = BELT_Z_MM - (GROOVE_WIDTH_MM + FLANGE_THICKNESS_MM) / 2   # -60.525 mm
    front_flange_z = BELT_Z_MM + (GROOVE_WIDTH_MM + FLANGE_THICKNESS_MM) / 2  # -50.475 mm

    new_parts = [
        dict(
            Name="GT3_KeyedDriver16T",
            Color=ALUMINUM,
            Density=2700,
            Shapes=[
                poly("16_tooth_GT3_profile", (0.0, 0.0, BELT_Z_MM), TOOTH_BODY_WIDTH_MM,
                     [gt3_teeth(R_DRIVER, DRIVER_TEETH)], holes=[((0.0, 0.0, 0.0), 4.04)]),
                annulus("Back_flange", (0.0, 0.0, back_flange_z), R_DRIVER + 1.6, FLANGE_THICKNESS_MM, 4.04),
                annulus("Front_flange", (0.0, 0.0, front_flange_z), R_DRIVER + 1.6, FLANGE_THICKNESS_MM, 4.04),
                annulus("Keyed_hub_D13p2", (0.0, 0.0, -61.9), 6.60, 4.10, 4.04),
                block("Pulley_keyway", "CutBox", (-1.02, 3.65, -64.1), (1.02, 5.02, -49.9)),
            ],
        ),
        dict(
            Name="GT3_DrivenPulley64T",
            Color=ALUMINUM,
            Density=2700,
            Shapes=[
                poly("64_tooth_GT3_profile", (0.0, 0.0, BELT_Z_MM), TOOTH_BODY_WIDTH_MM,
                     [gt3_teeth(R_DRIVEN, DRIVEN_TEETH)], holes=[((0.0, 0.0, 0.0), 5.04)]),
                annulus("Back_flange", (0.0, 0.0, back_flange_z), R_DRIVEN + 1.6, FLANGE_THICKNESS_MM, 5.04),
                annulus("Front_flange", (0.0, 0.0, front_flange_z), R_DRIVEN + 1.6, FLANGE_THICKNESS_MM, 5.04),
                annulus("Clamping_hub", (0.0, 0.0, -61.9), 11.25, 4.10, 5.04),
            ],
        ),
        dict(
            Name="GT3_TimingBelt231",
            Color=BLACK,
            Density=1200,
            Shapes=[
                poly("231_3MGT3_9_pitch_envelope", (0.0, 0.0, BELT_Z_MM), BELT_WIDTH_MM,
                     [belt_loop(BELT_BACK_ABOVE_PITCH_MM), belt_loop(-PLD_MM)]),
            ],
        ),
        dict(
            Name="GT3_StationaryFrame",
            Color=ORANGE,
            Density=2700,
            Shapes=[
                plate("Bearing_mount_and_GT3_standoff_holes", (0.0, 19.0, -45.0), (84.0, 112.0, 4.0), 8.0,
                      [((0.0, 0.0, 0.0), 17.2)] + [(p, 1.65) for p, _ in cartridge_holes] + standoff_holes + stay_holes),
            ],
        ),
        dict(
            Name="GT3_MotorPlate",
            Color=DARK,
            Density=2700,
            Shapes=[
                poly("GT3_motor_pilot_four_tension_slots", (0.0, C_GT3, -68.0), 4.0, plate_loops,
                     holes=[((0.0, C_GT3, 0.0), 11.8)] + standoff_holes),
            ],
        ),
    ]

    files = {k: rel(res(v)) for k, v in copy.deepcopy(pack["Files"]).items()}
    del files["StationaryFrame"]
    del files["MotorPlate"]
    del files["DrivenPulley"]
    del files["TimingBelt"]
    del files["KeyedDriver15T"]
    for spec in new_parts:
        files[spec["Name"]] = rel(CAD / f"GT3_{spec['Name']}.SLDPRT")

    slide_set = set(pack["Slide"])
    new_slide = []
    new_added_fit = []
    for name in pack["Slide"]:
        new_slide.append("KeyedDriver16T" if name == "KeyedDriver15T" else name)
    for name in pack["AddedFit"]:
        new_added_fit.append("KeyedDriver16T" if name == "KeyedDriver15T" else name)

    stay_coords = [mm((x, C_GT3 + dy, 0.0)) for x in (-STAY_X_MM, STAY_X_MM) for dy in (-STAY_DY_MM, STAY_DY_MM)]
    # M4Bolt hex head starts at local Z = -0.1 mm; seating at -70.105 mm keeps the head flush on MotorPlate (-70.0 mm).
    stay_bolt_coords = [mm((x, C_GT3 + dy, -70.105)) for x in (-STAY_X_MM, STAY_X_MM) for dy in (-STAY_DY_MM, STAY_DY_MM)]

    instances = []
    for item in copy.deepcopy(pack["Instances"]):
        name = item["Name"]
        if name == "StationaryFrame":
            item["Part"] = "GT3_StationaryFrame"
        elif name == "MotorPlate":
            item["Part"] = "GT3_MotorPlate"
        elif name == "DrivenPulley":
            item["Part"] = "GT3_DrivenPulley64T"
        elif name == "TimingBelt":
            item["Part"] = "GT3_TimingBelt231"
        elif name == "KeyedDriver15T":
            item["Name"] = "KeyedDriver16T"
            item["Part"] = "GT3_KeyedDriver16T"
            item["Position"][1] = round(item["Position"][1] + delta_c_m, 12)
        elif name in slide_set:
            item["Position"][1] = round(item["Position"][1] + delta_c_m, 12)
        elif name.startswith("MotorStayBolt_"):
            idx = int(name.split("_")[1]) - 1
            item["Position"] = stay_bolt_coords[idx]
        elif name.startswith("MotorStay_"):
            idx = int(name.split("_")[1]) - 1
            item["Position"] = stay_coords[idx]
        instances.append(item)

    tool_probes = copy.deepcopy(pack["ToolProbes"])
    for probe in tool_probes:
        probe["Transform"][10] = round(probe["Transform"][10] + delta_c_m, 12)

    whole = []
    for item in machine["Components"]:
        entry = copy.deepcopy(item)
        if entry["Name"] == "Detailed J2 shoulder":
            entry["File"] = rel(CAD / "J2_GT3_Packaged_Drive.SLDASM")
        else:
            old = (INTEGRATED / "CAD" / item["File"]).resolve()
            local = CAD / "arm-parts" / old.name
            if not local.exists():
                shutil.copy2(old, local)
            entry["File"] = rel(local)
        whole.append(entry)

    support = json.loads((SUPPORT / "source" / "support_layout.json").read_text(encoding="utf-8-sig"))
    density_map = {}
    for src in (legacy_j2["Parts"], support["Parts"], pack["Parts"], new_parts):
        for p in src:
            density_map[p["Name"]] = p["Density"]

    # Export STL meshes for all new/modified GT3 parts and all AddedFit parts + standoffs/bolts used in downstream sims.
    export_parts = sorted({spec["Name"] for spec in new_parts}
                          | {item["Part"] for item in instances if item["Name"] in new_added_fit}
                          | {"DriveStandoff", "M4Bolt"})
    export_densities = {name: density_map[name] for name in export_parts}

    specs = copy.deepcopy(pack["Specs"])
    specs.update({
        "BeltPart": "Gates 231-3MGT3-9 / 9400-53302",
        "DriverTeeth": DRIVER_TEETH,
        "DrivenTeeth": DRIVEN_TEETH,
        "BeltTeeth": BELT_TEETH,
        "BeltPitchMm": PITCH,
        "BeltLengthMm": BELT_LENGTH_MM,
        "BeltWidthMm": BELT_WIDTH_MM,
        "CenterDistanceMm": C_GT3,
        "StandoffPatternXMm": STAY_X_MM,
        "StandoffPatternDYMm": STAY_DY_MM,
        "BeltCatalog": "https://www.gates.com/content/dam/gates/home/knowledge-center/resource-library/catalogs/industrial-power-transmission-catalogue-en.pdf",
    })

    result = dict(
        Parts=new_parts,
        Instances=instances,
        Files=files,
        WholeArm=whole,
        Slide=new_slide,
        AddedFit=new_added_fit,
        ModifiedParts=[spec["Name"] for spec in new_parts],
        ModifiedInstances=[
            "StationaryFrame", "MotorPlate", "DrivenPulley", "TimingBelt", "KeyedDriver16T",
            "MotorStay_1", "MotorStay_2", "MotorStay_3", "MotorStay_4",
            "MotorStayBolt_1", "MotorStayBolt_2", "MotorStayBolt_3", "MotorStayBolt_4",
        ],
        BeltCheckIgnore=["KeyedDriver16T", "DrivenPulley"],
        ExportGeometryParts=export_parts,
        ExportPartDensities=export_densities,
        DriverCenterMm=C_GT3,
        LegacyDriverCenterMm=c_old_mm,
        BeltPlaneMm=BELT_Z_MM,
        FrontBearingCenterMm=support["FrontBearingCenterMm"],
        RearBearingCenterMm=support["RearBearingCenterMm"],
        SlotTravelMm=pack["SlotTravelMm"],
        ToolProbes=tool_probes,
        ThreadPairs=pack["ThreadPairs"] + [[f"CartridgeBolt_{k}", "StationaryFrame"] for k in range(1, 5)],
        LegacyJointPairs=[["StationaryFrame", "YawFoot"]],
        RemovalStepsMm=pack["RemovalStepsMm"],
        RemovedWithDrive=pack["RemovedWithDrive"],
        ServiceSkips=pack["ServiceSkips"],
        Specs=specs,
    )
    (SOURCE / "gt3_layout.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(
        f"GT3 layout ready: 16T/64T, L={BELT_LENGTH_MM:.0f} mm, C={C_GT3:.6f} mm "
        f"(delta={delta_c_mm:+.4f} mm), stays at (+/-{STAY_X_MM}, C+/-{STAY_DY_MM}), "
        f"{len(instances)} shoulder instances, {len(whole)} arm placements, {len(new_parts)} new parts."
    )


if __name__ == "__main__":
    main()
