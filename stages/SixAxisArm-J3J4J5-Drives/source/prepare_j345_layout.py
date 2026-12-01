"""Generate native SolidWorks 2024 part specs and full-arm layout for real J3/J4/J5 drives & 24 V brakes."""

import copy
import json
import shutil
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parents[1]
rel = lambda p: Path(p).resolve().relative_to(REPO).as_posix()
res = lambda p: Path(p) if Path(p).is_absolute() else (REPO / p)
SOURCE = ROOT / "source"
CAD = ROOT / "CAD"
GT3 = ROOT.parent / "SixAxisArm-J2-GT3"

for folder in (CAD / "arm-parts", SOURCE / "geometry", ROOT / "output"):
    folder.mkdir(parents=True, exist_ok=True)

# Material / appearance RGB colors
ORANGE = [0.89, 0.34, 0.08]
SLATE = [0.21, 0.26, 0.31]
MOTOR_DARK = [0.11, 0.13, 0.16]
MOTOR_STACK = [0.23, 0.25, 0.29]
GEAR_STEEL = [0.58, 0.62, 0.66]
BRAKE_BLACK = [0.08, 0.09, 0.11]
ENCODER_BLUE = [0.14, 0.42, 0.68]
COUPLER_AL = [0.76, 0.80, 0.84]
BOLT_STEEL = [0.46, 0.49, 0.54]


def mm(values):
    return [round(v / 1000.0, 12) for v in values]


def shape(name, kind, center, size, axis=2, radius=0.0, holes=()):
    return dict(
        Name=name,
        Kind=kind,
        Center=mm(center),
        Size=mm(size),
        Axis=axis,
        Radius=radius / 1000.0,
        Holes=[dict(Center=mm(p), Radius=rad / 1000.0) for p, rad in holes],
        Contours=[],
    )


def box(name, center, size, holes=()):
    return shape(name, "Box", center, size, axis=2, radius=0.0, holes=holes)


def rrect(name, center, size, axis, radius, holes=()):
    return shape(name, "RoundRect", center, size, axis=axis, radius=radius, holes=holes)


def cyl(name, center, outer_r, length, axis, holes=()):
    return shape(name, "Cylinder", center, (outer_r, length), axis=axis, holes=holes)


def tube(name, center, outer_r, length, inner_r, axis, holes=()):
    return shape(name, "Tube", center, (outer_r, length, inner_r), axis=axis, holes=holes)


def hexhead(name, center, outer_r, length, axis):
    return shape(name, "Hex", center, (outer_r, length), axis=axis)


def cut_cyl(name, center, rad, depth, axis):
    return shape(name, "CutCylinder", center, (rad, depth), axis=axis)


def cut_box(name, center, size, axis):
    return shape(name, "CutBox", center, size, axis=axis)


def id_pose(pos_mm):
    return [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, *[round(v / 1000.0, 12) for v in pos_mm], 1.0, 0.0, 0.0, 0.0]


def make_bolt_part(name, head_r, head_len, shank_r, shank_len, axis, tip_dir):
    """Create an M3 bolt with head at origin (slightly offset 0.05 mm) and shank pointing along tip_dir (+1 or -1)."""
    def pt(s):
        v = [0.0, 0.0, 0.0]
        v[axis] = s
        return tuple(v)

    head_c = pt(-tip_dir * (0.05 + head_len / 2.0))
    # Overlap shank 0.2 mm into head for guaranteed single solid body merge in SolidWorks
    shank_c = pt(tip_dir * ((shank_len - 0.2) / 2.0))
    return dict(
        Name=name,
        Color=BOLT_STEEL,
        Density=7850,
        Shapes=[
            cyl(f"{name}_head", head_c, head_r, head_len, axis),
            cyl(f"{name}_shank", shank_c, shank_r, shank_len + 0.2, axis),
        ],
    )


def build_parts():
    # Coordinates inside UpperArm local frame: Origin = [0, 25, 125] mm; J3 elbow axis = (0, 24.0, 170.0)
    j3_bolts_ua = [((sx * 13.0, 0.0, 170.0 + sz * 13.0), 1.60) for sx in (-1, 1) for sz in (-1, 1)]
    j3_cbore_shapes = [
        cut_cyl(f"J3_bolt_cbore_{i+1}", (sx * 13.0, 22.35, 170.0 + sz * 13.0), 3.15, 3.80, 1)
        for i, (sx, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)))
    ]
    j3_hole_shapes = [
        cut_cyl(f"J3_mount_hole_{i+1}", (sx * 13.0, 17.0, 170.0 + sz * 13.0), 1.60, 14.40, 1)
        for i, (sx, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)))
    ]
    upper_arm = dict(
        Name="UpperArm_J3Interface",
        Color=ORANGE,
        Density=1400,
        Shapes=[
            # 3.0 mm +Y relief vs legacy web (world Y: 48.5 -> 45.5 mm) so NEMA 11 J4 clears UpperArm at J3 = -90 deg.
            rrect(
                "Relieved_upper_arm_web",
                (0.0, 15.25, 85.0),
                (46.0, 10.5, 154.0),
                1,
                7.0,
                holes=[((-10.0, 0.0, 44.0), 1.65), ((-10.0, 0.0, 66.0), 1.65), ((10.0, 0.0, 44.0), 1.65), ((10.0, 0.0, 66.0), 1.65)],
            ),
            cyl("J3_MountHub", (0.0, 16.975, 170.0), 23.0, 13.95, 1),
            cut_cyl("J3_PilotRecess", (0.0, 11.0, 170.0), 11.15, 2.40, 1),
            cut_cyl("J3_ShaftClearance", (0.0, 14.0, 170.0), 5.20, 8.20, 1),
            cut_cyl("J3_CouplerPocket", (0.0, 21.1, 170.0), 11.00, 6.40, 1),
            *j3_hole_shapes,
            *j3_cbore_shapes,
        ],
    )

    # Coordinates inside Forearm local frame: Origin = [0, 49, 295] mm; J4 axis = (X, 12.0, 0.0)
    forearm = dict(
        Name="Forearm_J4Housing",
        Color=ORANGE,
        Density=1450,
        Shapes=[
            # J3 output hub (local Y in [0.05, 21.95] -> world Y in [49.05, 70.95], mating ElbowCover at Y=71.0)
            cyl("J3_Hub", (0.0, 11.0, 0.0), 22.0, 21.90, 1),
            # Top & bottom open-frame C-rails bridging J3_Hub to J4_Bulkhead with >= 1.0 mm clear around 28x28 J4 stack
            box("Top_Structural_Rail", (79.0, 12.0, 17.25), (140.0, 20.0, 4.50)),
            box("Bottom_Structural_Rail", (79.0, 12.0, -17.25), (140.0, 20.0, 4.50)),
            # Rear +Y bridge stiffener behind J4 encoder (X in [28, 52]: clear of ElbowCover R=27 mm and J4 encoder X>=54.8)
            box("Rear_Y_Bridge", (40.0, 22.0, 0.0), (24.0, 5.0, 31.0)),
            # J4 front bulkhead (local X in [144.95, 154.95] -> world X in [144.95, 154.95])
            cyl("J4_Bulkhead", (149.95, 12.0, 0.0), 20.0, 10.00, 0),
            # Pockets & mount holes
            cut_cyl("J3_CouplerPocket", (0.0, 5.65, 0.0), 10.10, 11.60, 1),
            cut_cyl("J4_PilotRecess", (146.05, 12.0, 0.0), 11.15, 2.40, 0),
            cut_cyl("J4_CouplerPocket", (151.1, 12.0, 0.0), 9.20, 8.40, 0),
            *[
                cut_cyl(f"J4_mount_hole_{i+1}", (150.0, 12.0 + sy * 11.5, sz * 11.5), 1.60, 10.60, 0)
                for i, (sy, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)))
            ],
            *[
                cut_cyl(f"J4_bolt_cbore_{i+1}", (153.30, 12.0 + sy * 11.5, sz * 11.5), 3.15, 3.80, 0)
                for i, (sy, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)))
            ],
        ],
    )

    # Coordinates inside WristRoll local frame: Origin = [155, 61, 295] mm; J5 axis = (33.0, Y, 0.0)
    wrist_roll = dict(
        Name="WristRoll_J5Housing",
        Color=SLATE,
        Density=1800,
        Shapes=[
            cyl("J4_BearingHub", (9.0, 0.0, 0.0), 18.0, 17.95, 0),
            # Offset neck leaves world X >= 173.0 completely clear for J5 gearbox at local X >= 19.0
            box("WristRoll_Neck", (14.5, 3.0, 0.0), (7.0, 16.0, 28.0)),
            # J5 mount flange: world Y in [64.0, 72.0] -> local Y in [3.0, 11.0], 30x30 mm rounded square
            rrect("J5_MountFlange", (32.25, 7.0, 0.0), (31.5, 8.0, 30.0), 1, 3.5),
            cut_cyl("J4_CouplerSocket", (4.65, 0.0, 0.0), 8.60, 9.60, 0),
            cut_cyl("J5_PilotRecess", (33.0, 4.05, 0.0), 11.15, 2.30, 1),
            cut_cyl("J5_ShaftClearance", (33.0, 7.0, 0.0), 6.00, 8.40, 1),
            *[
                cut_cyl(f"J5_mount_hole_{i+1}", (33.0 + sx * 11.5, 7.0, sz * 11.5), 1.60, 8.60, 1)
                for i, (sx, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)))
            ],
            *[
                cut_cyl(f"J5_bolt_cbore_{i+1}", (33.0 + sx * 11.5, 9.35, sz * 11.5), 3.15, 3.80, 1)
                for i, (sx, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)))
            ],
        ],
    )

    # J3 Commercial Drive Parts (centered in J3 drive datum = UpperArm (0, 10.0, 170.0), local +Y points along drive axis)
    # Using datum at the mounting face (UpperArm local (0, 10.0, 170.0) = world (0, 35.0, 295.0))
    j3_m3_holes = [((sx * 13.0, 0.0, sz * 13.0), 1.30) for sx in (-1, 1) for sz in (-1, 1)]
    j3_pg14 = dict(
        Name="J3_PG14_Gearbox",
        Color=GEAR_STEEL,
        Density=7800,
        Shapes=[
            rrect("PG14_front_flange", (0.0, -3.0, 0.0), (35.0, 6.0, 35.0), 1, 3.5, holes=j3_m3_holes),
            cyl("PG14_pilot", (0.0, 1.0, 0.0), 11.0, 2.00, 1),
            cyl("PG14_barrel", (0.0, -19.4, 0.0), 16.5, 26.80, 1),
            rrect("PG14_rear_adapter", (0.0, -34.8, 0.0), (35.0, 4.0, 35.0), 1, 3.5),
            cyl("PG14_output_shaft", (0.0, 9.0, 0.0), 3.0, 18.00, 1),
            cut_box("PG14_shaft_D_flat", (0.0, 12.0, 3.0), (6.4, 12.4, 1.2), 1),
        ],
    )
    j3_motor = dict(
        Name="J3_14HS20_Motor",
        Color=MOTOR_DARK,
        Density=7600,
        Shapes=[
            rrect("Motor_front_cap", (0.0, -5.0, 0.0), (35.0, 10.0, 35.0), 1, 3.0),
            rrect("Motor_stator_core", (0.0, -26.0, 0.0), (34.4, 32.0, 34.4), 1, 2.0),
            rrect("Motor_rear_cap", (0.0, -47.0, 0.0), (35.0, 10.0, 35.0), 1, 3.0),
            cyl("Motor_rear_shaft", (0.0, -66.5, 0.0), 2.5, 29.00, 1),
        ],
    )
    j3_brake = dict(
        Name="J3_SWB004_Brake",
        Color=BRAKE_BLACK,
        Density=6800,
        Shapes=[
            rrect("SWB004_housing", (0.0, -12.0, 0.0), (35.0, 24.0, 35.0), 1, 3.5, holes=[((0.0, 0.0, 0.0), 2.65)]),
        ],
    )
    j3_encoder = dict(
        Name="J3_RearEncoder",
        Color=ENCODER_BLUE,
        Density=2200,
        Shapes=[
            cyl("Encoder_cap", (0.0, -5.5, 0.0), 14.0, 11.0, 1),
            cut_cyl("Encoder_shaft_pocket", (0.0, -2.5, 0.0), 2.65, 6.20, 1),
        ],
    )
    j3_coupler = dict(
        Name="J3_OutputCoupler",
        Color=COUPLER_AL,
        Density=2700,
        Shapes=[
            tube("J3_rigid_coupler_hub", (0.0, 0.0, 0.0), 9.80, 16.0, 3.10, 1),
        ],
    )
    j3_bolt = make_bolt_part("J3_M3x16Bolt", 2.70, 3.0, 1.45, 16.0, 1, -1)

    # J4 Commercial Drive Parts (datum = J4 bulkhead face at Forearm local (144.95, 12.0, 0.0), axis = 0)
    j4_m3_holes = [((0.0, sy * 11.5, sz * 11.5), 1.30) for sy in (-1, 1) for sz in (-1, 1)]
    j4_pg5 = dict(
        Name="J4_PG5_Gearbox",
        Color=GEAR_STEEL,
        Density=7600,
        Shapes=[
            rrect("PG5_front_flange", (-3.0, 0.0, 0.0), (6.0, 28.0, 28.0), 0, 3.0, holes=j4_m3_holes),
            cyl("PG5_pilot", (1.0, 0.0, 0.0), 11.0, 2.00, 0),
            cyl("PG5_barrel", (-15.6, 0.0, 0.0), 13.5, 19.20, 0),
            rrect("PG5_rear_adapter", (-27.2, 0.0, 0.0), (4.0, 28.0, 28.0), 0, 3.0),
            cyl("PG5_output_shaft", (9.0, 0.0, 0.0), 3.0, 18.00, 0),
            cut_box("PG5_shaft_D_flat", (12.0, 0.0, 3.0), (12.4, 6.4, 1.2), 0),
        ],
    )
    j4_motor = dict(
        Name="J4_11HS12_Motor",
        Color=MOTOR_DARK,
        Density=7500,
        Shapes=[
            rrect("Motor_front_cap", (-4.5, 0.0, 0.0), (9.0, 28.0, 28.0), 0, 2.5),
            rrect("Motor_stator_core", (-15.75, 0.0, 0.0), (13.5, 27.4, 27.4), 0, 1.8),
            rrect("Motor_rear_cap", (-27.0, 0.0, 0.0), (9.0, 28.0, 28.0), 0, 2.5),
            cyl("Motor_rear_shaft", (-43.5, 0.0, 0.0), 2.5, 24.00, 0),
        ],
    )
    j4_brake = dict(
        Name="J4_SWB003_Brake",
        Color=BRAKE_BLACK,
        Density=6800,
        Shapes=[
            rrect("SWB003_housing", (-10.0, 0.0, 0.0), (20.0, 28.0, 28.0), 0, 3.0, holes=[((0.0, 0.0, 0.0), 2.65)]),
        ],
    )
    j4_encoder = dict(
        Name="J4_RearEncoder",
        Color=ENCODER_BLUE,
        Density=2200,
        Shapes=[
            cyl("Encoder_cap", (-4.65, 0.0, 0.0), 12.0, 9.3, 0),
            cut_cyl("Encoder_shaft_pocket", (-2.25, 0.0, 0.0), 2.65, 4.70, 0),
        ],
    )
    j4_coupler = dict(
        Name="J4_OutputCoupler",
        Color=COUPLER_AL,
        Density=2700,
        Shapes=[
            tube("J4_rigid_coupler_hub", (0.0, 0.0, 0.0), 8.30, 14.0, 3.10, 0),
        ],
    )
    j4_bolt = make_bolt_part("J4_M3x14Bolt", 2.70, 3.0, 1.45, 14.0, 0, -1)

    # J5 Commercial Drive Parts (datum = WristRoll flange -Y face at WristRoll local (33.0, 3.0, 0.0), axis = 1)
    j5_m3_holes = [((sx * 11.5, 0.0, sz * 11.5), 1.30) for sx in (-1, 1) for sz in (-1, 1)]
    j5_pg27 = dict(
        Name="J5_PG27_Gearbox",
        Color=GEAR_STEEL,
        Density=7600,
        Shapes=[
            rrect("PG27_front_flange", (0.0, -3.0, 0.0), (28.0, 6.0, 28.0), 1, 3.0, holes=j5_m3_holes),
            cyl("PG27_pilot", (0.0, 1.0, 0.0), 11.0, 2.00, 1),
            cyl("PG27_barrel", (0.0, -18.5, 0.0), 13.5, 25.00, 1),
            rrect("PG27_rear_adapter", (0.0, -33.0, 0.0), (28.0, 4.0, 28.0), 1, 3.0),
            # 17.95 mm shaft reaches world Y = 64.0 + 17.95 = 81.95 mm (0.05 mm clear before legacy D_WristPitch at Y=82.0)
            cyl("PG27_output_shaft", (0.0, 8.975, 0.0), 3.0, 17.95, 1),
            cut_box("PG27_shaft_D_flat", (0.0, 12.0, 3.0), (6.4, 12.0, 1.2), 1),
        ],
    )
    j5_motor = copy.deepcopy(j3_motor)
    j5_motor["Name"] = "J5_11HS12_Motor"
    j5_motor["Density"] = 7500
    j5_motor["Shapes"] = [
        rrect("Motor_front_cap", (0.0, -4.5, 0.0), (28.0, 9.0, 28.0), 1, 2.5),
        rrect("Motor_stator_core", (0.0, -15.75, 0.0), (27.4, 13.5, 27.4), 1, 1.8),
        rrect("Motor_rear_cap", (0.0, -27.0, 0.0), (28.0, 9.0, 28.0), 1, 2.5),
        cyl("Motor_rear_shaft", (0.0, -43.5, 0.0), 2.5, 24.00, 1),
    ]
    j5_brake = dict(
        Name="J5_SWB003_Brake",
        Color=BRAKE_BLACK,
        Density=6800,
        Shapes=[
            rrect("SWB003_housing", (0.0, -10.0, 0.0), (28.0, 20.0, 28.0), 1, 3.0, holes=[((0.0, 0.0, 0.0), 2.65)]),
        ],
    )
    j5_encoder = dict(
        Name="J5_RearEncoder",
        Color=ENCODER_BLUE,
        Density=2200,
        Shapes=[
            cyl("Encoder_cap", (0.0, -4.65, 0.0), 12.0, 9.3, 1),
            cut_cyl("Encoder_shaft_pocket", (0.0, -2.25, 0.0), 2.65, 4.70, 1),
        ],
    )
    j5_coupler = dict(
        Name="J5_OutputCoupler",
        Color=COUPLER_AL,
        Density=2700,
        Shapes=[
            tube("J5_rigid_coupler_hub", (0.0, 0.0, 0.0), 9.80, 9.0, 3.10, 1),
        ],
    )
    j5_bolt = make_bolt_part("J5_M3x14Bolt", 2.70, 3.0, 1.45, 14.0, 1, -1)

    return [
        upper_arm, forearm, wrist_roll,
        j3_pg14, j3_motor, j3_brake, j3_encoder, j3_coupler, j3_bolt,
        j4_pg5, j4_motor, j4_brake, j4_encoder, j4_coupler, j4_bolt,
        j5_pg27, j5_motor, j5_brake, j5_encoder, j5_coupler, j5_bolt,
    ]


def inst(name, part, parent, pos_mm, role, group, include_in_drive=True):
    return dict(
        Name=name,
        Part=part,
        Parent=parent,
        Position=mm(pos_mm),
        Rotation=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        Role=role,
        Group=group,
        IncludeInDrive=include_in_drive,
    )


def main():
    parts = build_parts()
    files = {p["Name"]: rel(CAD / f"J345_{p['Name']}.SLDPRT") for p in parts}

    # Subassembly 1: J3 Elbow Drive (in UpperArm local frame [0, 25, 125] mm)
    j3_instances = [
        inst("UpperArm_J3Interface", "UpperArm_J3Interface", "", (0.0, 0.0, 0.0), "Anchor", "UpperArm", False),
        inst("J3_PG14_Gearbox", "J3_PG14_Gearbox", "UpperArm_J3Interface", (0.0, 10.0, 170.0), "Mount", "UpperArm"),
        inst("J3_14HS20_Motor", "J3_14HS20_Motor", "J3_PG14_Gearbox", (0.0, -26.85, 170.0), "Mount", "UpperArm"),
        inst("J3_SWB004_Brake", "J3_SWB004_Brake", "J3_14HS20_Motor", (0.0, -78.90, 170.0), "Mount", "UpperArm"),
        inst("J3_RearEncoder", "J3_RearEncoder", "J3_SWB004_Brake", (0.0, -102.95, 170.0), "Mount", "UpperArm"),
        *[
            inst(f"J3_M3Bolt_{i+1}", "J3_M3x16Bolt", "UpperArm_J3Interface", (sx * 13.0, 20.55, 170.0 + sz * 13.0), "Mount", "UpperArm")
            for i, (sx, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)))
        ],
        inst("J3_OutputCoupler", "J3_OutputCoupler", "J3_PG14_Gearbox", (0.0, 26.8, 170.0), "Mount", "Forearm"),
    ]

    # Subassembly 2: J4 Forearm Drive (in Forearm local frame [0, 49, 295] mm)
    j4_instances = [
        inst("Forearm_J4Housing", "Forearm_J4Housing", "", (0.0, 0.0, 0.0), "Anchor", "Forearm", False),
        inst("J4_PG5_Gearbox", "J4_PG5_Gearbox", "Forearm_J4Housing", (144.95, 12.0, 0.0), "Mount", "Forearm"),
        inst("J4_11HS12_Motor", "J4_11HS12_Motor", "J4_PG5_Gearbox", (115.70, 12.0, 0.0), "Mount", "Forearm"),
        inst("J4_SWB003_Brake", "J4_SWB003_Brake", "J4_11HS12_Motor", (84.15, 12.0, 0.0), "Mount", "Forearm"),
        inst("J4_RearEncoder", "J4_RearEncoder", "J4_SWB003_Brake", (64.10, 12.0, 0.0), "Mount", "Forearm"),
        *[
            inst(f"J4_M3Bolt_{i+1}", "J4_M3x14Bolt", "Forearm_J4Housing", (151.45, 12.0 + sy * 11.5, sz * 11.5), "Mount", "Forearm")
            for i, (sy, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)))
        ],
        inst("J4_OutputCoupler", "J4_OutputCoupler", "J4_PG5_Gearbox", (156.50, 12.0, 0.0), "Mount", "WristRoll"),
    ]

    # Subassembly 3: J5 Wrist Drive (in WristRoll local frame [155, 61, 295] mm)
    j5_instances = [
        inst("WristRoll_J5Housing", "WristRoll_J5Housing", "", (0.0, 0.0, 0.0), "Anchor", "WristRoll", False),
        inst("J5_PG27_Gearbox", "J5_PG27_Gearbox", "WristRoll_J5Housing", (33.0, 3.0, 0.0), "Mount", "WristRoll"),
        inst("J5_11HS12_Motor", "J5_11HS12_Motor", "J5_PG27_Gearbox", (33.0, -32.05, 0.0), "Mount", "WristRoll"),
        inst("J5_SWB003_Brake", "J5_SWB003_Brake", "J5_11HS12_Motor", (33.0, -63.60, 0.0), "Mount", "WristRoll"),
        inst("J5_RearEncoder", "J5_RearEncoder", "J5_SWB003_Brake", (33.0, -83.65, 0.0), "Mount", "WristRoll"),
        *[
            inst(f"J5_M3Bolt_{i+1}", "J5_M3x14Bolt", "WristRoll_J5Housing", (33.0 + sx * 11.5, 7.50, sz * 11.5), "Mount", "WristRoll")
            for i, (sx, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)))
        ],
        inst("J5_OutputCoupler", "J5_OutputCoupler", "J5_PG27_Gearbox", (33.0, 16.45, 0.0), "Mount", "WristPitch"),
    ]

    # Build WholeArm placements inheriting J2 GT3 + untouched arm/gripper parts + new J3/J4/J5 subassemblies
    gt3_layout = json.loads((GT3 / "source" / "gt3_layout.json").read_text(encoding="utf-8-sig"))
    replaced_whole_names = {
        "Updated upper arm",
        "Forearm",
        "WristRoll",
        "ForearmSidePanel",
        "ForearmPanelScrew1",
        "ForearmPanelScrew2",
        "ForearmPanelScrew3",
        "ForearmPanelScrew4",
    }
    whole_arm = []
    for item in gt3_layout["WholeArm"]:
        if item["Name"] in replaced_whole_names:
            continue
        entry = copy.deepcopy(item)
        if item["Name"] == "Detailed J2 shoulder":
            # Point directly to J2_GT3_Packaged_Drive.SLDASM
            entry["File"] = rel(GT3 / "CAD" / "J2_GT3_Packaged_Drive.SLDASM")
        else:
            src = res(item["File"]).resolve()
            dst = CAD / "arm-parts" / src.name
            if not dst.exists():
                shutil.copy2(src, dst)
            entry["File"] = rel(dst)
        whole_arm.append(entry)

    # Add J3, J4, J5 subassemblies to WholeArm at respective link origins
    whole_arm.extend([
        dict(Name="J3 Elbow Drive Subassembly", File=rel(CAD / "J3_Elbow_Drive.SLDASM"), Transform=id_pose((0.0, 25.0, 125.0))),
        dict(Name="J4 Forearm Drive Subassembly", File=rel(CAD / "J4_Forearm_Drive.SLDASM"), Transform=id_pose((0.0, 49.0, 295.0))),
        dict(Name="J5 Wrist Drive Subassembly", File=rel(CAD / "J5_Wrist_Drive.SLDASM"), Transform=id_pose((155.0, 61.0, 295.0))),
    ])

    # Explicit genuine thread engagements ONLY (M3 mounting bolts into UpperArm/Forearm/WristRoll & gearboxes; legacy web & elbow bolts)
    thread_pairs = [
        *[ [f"J3_M3Bolt_{i}", "UpperArm_J3Interface"] for i in range(1, 5) ],
        *[ [f"J3_M3Bolt_{i}", "J3_PG14_Gearbox"] for i in range(1, 5) ],
        *[ [f"J4_M3Bolt_{i}", "Forearm_J4Housing"] for i in range(1, 5) ],
        *[ [f"J4_M3Bolt_{i}", "J4_PG5_Gearbox"] for i in range(1, 5) ],
        *[ [f"J5_M3Bolt_{i}", "WristRoll_J5Housing"] for i in range(1, 5) ],
        *[ [f"J5_M3Bolt_{i}", "J5_PG27_Gearbox"] for i in range(1, 5) ],
        *[ [f"J2 arm bolt {i}", "UpperArm_J3Interface"] for i in range(1, 5) ],
        *[ [f"ElbowScrew{i}", "Forearm_J4Housing"] for i in range(1, 7) ],
    ]

    world_checks = [
        dict(Name="UpperArm_J3Interface", Part="UpperArm_J3Interface", Transform=id_pose((0.0, 25.0, 125.0))),
        dict(Name="Forearm_J4Housing", Part="Forearm_J4Housing", Transform=id_pose((0.0, 49.0, 295.0))),
        dict(Name="WristRoll_J5Housing", Part="WristRoll_J5Housing", Transform=id_pose((155.0, 61.0, 295.0))),
        *[
            dict(
                Name=item["Name"],
                Part=item["Part"],
                Transform=id_pose((item["Position"][0] * 1000.0, item["Position"][1] * 1000.0 + 25.0, item["Position"][2] * 1000.0 + 125.0)),
            )
            for item in j3_instances if item["IncludeInDrive"]
        ],
        *[
            dict(
                Name=item["Name"],
                Part=item["Part"],
                Transform=id_pose((item["Position"][0] * 1000.0, item["Position"][1] * 1000.0 + 49.0, item["Position"][2] * 1000.0 + 295.0)),
            )
            for item in j4_instances if item["IncludeInDrive"]
        ],
        *[
            dict(
                Name=item["Name"],
                Part=item["Part"],
                Transform=id_pose((item["Position"][0] * 1000.0 + 155.0, item["Position"][1] * 1000.0 + 61.0, item["Position"][2] * 1000.0 + 295.0)),
            )
            for item in j5_instances if item["IncludeInDrive"]
        ],
    ]

    export_parts = [p["Name"] for p in parts]
    export_densities = {p["Name"]: p["Density"] for p in parts}

    vendor_specs = {
        "J3": {
            "MotorGearbox": "STEPPERONLINE 14HS20-1504S-PG14 (dual-shaft for rear brake)",
            "Brake": "STEPPERONLINE SWB-004 (24 VDC non-excited)",
            "Ratio": 13.73,
            "Efficiency": 0.80,
            "MotorHoldingNm": 0.40,
            "BrakeHoldingNm": 0.32,
            "OutputBrakeNominalNm": round(0.32 * 13.73 * 0.80, 3),
            "GearboxMaxPermissibleNm": 3.00,
            "GearboxMomentPermissibleNm": 5.00,
            "MotorGearboxMassKg": 0.400,
            "BrakeMassKg": 0.140,
            "BrakeCoilPowerW": 6.1,
            "FrameMm": "35 x 35",
            "StackLengthMm": {"Gearbox": 36.8, "Motor": 52.0, "Brake": 24.0, "Encoder": 11.0},
            "RotorInertiaKgM2": 5.4e-6,
        },
        "J4": {
            "MotorGearbox": "STEPPERONLINE 11HS12-0674S-PG5 (dual-shaft for rear brake)",
            "Brake": "STEPPERONLINE SWB-003 (24 VDC non-excited)",
            "Ratio": 5.18,
            "Efficiency": 0.90,
            "MotorHoldingNm": 0.07,
            "BrakeHoldingNm": 0.06,
            "OutputBrakeNominalNm": round(0.06 * 5.18 * 0.90, 3),
            "GearboxMaxPermissibleNm": 3.00,
            "GearboxMomentPermissibleNm": 5.00,
            "MotorGearboxMassKg": 0.120,
            "BrakeMassKg": 0.060,
            "BrakeCoilPowerW": 1.4,
            "FrameMm": "28 x 28",
            "StackLengthMm": {"Gearbox": 29.2, "Motor": 31.5, "Brake": 20.0, "Encoder": 9.3},
            "RotorInertiaKgM2": 9.0e-7,
        },
        "J5": {
            "MotorGearbox": "STEPPERONLINE 11HS12-0674S-PG27 (dual-shaft for rear brake)",
            "Brake": "STEPPERONLINE SWB-003 (24 VDC non-excited)",
            "Ratio": 26.85,
            "Efficiency": 0.81,
            "MotorHoldingNm": 0.07,
            "BrakeHoldingNm": 0.06,
            "OutputBrakeNominalNm": round(0.06 * 26.85 * 0.81, 3),
            "GearboxMaxPermissibleNm": 3.00,
            "GearboxMomentPermissibleNm": 5.00,
            "MotorGearboxMassKg": 0.150,
            "BrakeMassKg": 0.060,
            "BrakeCoilPowerW": 1.4,
            "FrameMm": "28 x 28",
            "StackLengthMm": {"Gearbox": 35.0, "Motor": 31.5, "Brake": 20.0, "Encoder": 9.3},
            "RotorInertiaKgM2": 9.0e-7,
        },
        "VendorSources": [
            "https://www.omc-stepperonline.com/nema-14-stepper-motor-bipolar-l-52mm-w-gear-ratio-14-1-planetary-gearbox-14hs20-1504s-pg14",
            "https://www.omc-stepperonline.com/nema-11-stepper-motor-bipolar-l-31-5mm-w-gear-ratio-5-1-planetary-gearbox-11hs12-0674s-pg5",
            "https://www.omc-stepperonline.com/nema-11-stepper-motor-bipolar-l-31-5mm-w-gear-ratio-27-1-planetary-gearbox-11hs12-0674s-pg27",
            "https://www.omc-stepperonline.com/non-excited-brake-0-32nm-24vdc-holding-brake-for-nema-14-stepper-motor-swb-004",
            "https://www.omc-stepperonline.com/non-excited-brake-0-06nm-24vdc-holding-brake-for-nema-11-14-stepper-motor-swb-003",
        ],
    }

    layout = dict(
        Parts=parts,
        Files=files,
        Subassemblies=[
            dict(File="J3_Elbow_Drive.SLDASM", Instances=j3_instances),
            dict(File="J4_Forearm_Drive.SLDASM", Instances=j4_instances),
            dict(File="J5_Wrist_Drive.SLDASM", Instances=j5_instances),
        ],
        WholeArm=whole_arm,
        WorldChecks=world_checks,
        ThreadPairs=thread_pairs,
        ExportGeometryParts=export_parts,
        ExportPartDensities=export_densities,
        Specs=vendor_specs,
    )
    (SOURCE / "j345_layout.json").write_text(json.dumps(layout, indent=2) + "\n", encoding="utf-8")
    print(f"Prepared j345_layout.json: {len(parts)} new native parts, 3 subassemblies, {len(whole_arm)} WholeArm components.")


if __name__ == "__main__":
    main()
