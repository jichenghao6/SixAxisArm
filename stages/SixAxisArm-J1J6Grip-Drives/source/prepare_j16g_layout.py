"""Generate native SolidWorks 2024 part specs and full-arm layout for real J1, J6, and Gripper drives."""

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
J345 = ROOT.parent / "SixAxisArm-J3J4J5-Drives"

for folder in (CAD / "arm-parts", SOURCE / "geometry", ROOT / "output"):
    folder.mkdir(parents=True, exist_ok=True)

SLATE = [0.21, 0.26, 0.31]
MOTOR_DARK = [0.11, 0.13, 0.16]
GEAR_STEEL = [0.58, 0.62, 0.66]
BRASS = [0.78, 0.62, 0.22]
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


def cut_cyl(name, center, rad, depth, axis):
    return shape(name, "CutCylinder", center, (rad, depth), axis=axis)


def cut_box(name, center, size, axis):
    return shape(name, "CutBox", center, size, axis=axis)


def id_pose(pos_mm):
    return [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, *[round(v / 1000.0, 12) for v in pos_mm], 1.0, 0.0, 0.0, 0.0]


def make_bolt_part(name, head_r, head_len, shank_r, shank_len, axis, tip_dir):
    def pt(s):
        v = [0.0, 0.0, 0.0]
        v[axis] = s
        return tuple(v)

    head_c = pt(-tip_dir * (0.05 + head_len / 2.0))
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
    # =========================================================================
    # 1. J1 BASE DRIVE PARTS (Base frame = World [0,0,0])
    # =========================================================================
    anchor_holes = [((sx * 63.0, sy * 54.0, 9.0), 4.30) for sx in (-1, 1) for sy in (-1, 1)]
    j1_flange_holes = [((55.0, 0.0, 23.5), 11.20)] + [
        ((55.0, sy * 13.0, 23.5 + sz * 13.0), 1.68) for sy in (-1, 1) for sz in (-1, 1)
    ]

    base_housing = dict(
        Name="Base_J1Housing",
        Color=SLATE,
        Density=2700,
        Shapes=[
            # Main base mounting footprint keeping Z <= 17.95 below FootWasher1..4 (Z=18.0)
            rrect("base_plate", (0.0, 0.0, 8.975), (164.0, 148.0, 17.95), 2, 10.0, holes=anchor_holes),
            # Inner turret support boss fitting inside YawDustSeal bore (R_in = 30.3 mm at Z=32..40)
            tube("center_pedestal_low", (0.0, 0.0, 24.90), 29.5, 14.0, 16.6, 2),
            tube("center_pedestal_top", (0.0, 0.0, 36.90), 29.5, 10.1, 20.0, 2),
            # Outer seal ring below YawDustSeal (Z_min = 32.0)
            tube("outer_seal_skirt", (0.0, 0.0, 24.90), 51.0, 14.0, 31.0, 2),
            # +X outrigger drive floor and bulkhead for 14HS13-0804S-PG19 (Z_max = 41.45 < 46.33 Turret overhang)
            box("j1_outrigger_floor", (93.0, 0.0, 3.90), (82.0, 36.0, 3.80)),
            cut_box("j1_motor_out_pocket", (96.0, 0.0, 12.20), (88.0, 36.4, 12.50), 2),
            rrect("j1_motor_bulkhead", (55.0, 0.0, 23.5), (6.0, 36.0, 35.9), 0, 3.5, holes=j1_flange_holes),
            box("j1_rib_pos_y", (93.0, 19.8, 14.0), (82.0, 3.6, 20.0)),
            box("j1_rib_neg_y", (93.0, -19.8, 14.0), (82.0, 3.6, 20.0)),
            # +X horizontal tunnel through pedestal & skirt for J1 miter drive pinion (Z=23.5)
            cut_box("j1_pinion_tunnel", (32.0, 0.0, 23.5), (44.0, 32.0, 26.0), 0),
        ],
    )

    # STEPPERONLINE 14HS13-0804S-PG19 (NEMA 14, 35x35, PG19 gearbox 35.8mm + motor 34.0mm = 69.8mm, 0.320 kg)
    j1_pg19 = dict(
        Name="J1_PG19_Gearbox",
        Color=GEAR_STEEL,
        Density=3100,
        Shapes=[
            rrect("j1_pg19_body", (0.0, 0.0, 0.0), (35.8, 35.0, 35.0), 0, 3.0),
            cyl("j1_pg19_pilot", (-20.65, 0.0, 0.0), 10.95, 5.5, 0),
            cyl("j1_pg19_shaft", (-30.40, 0.0, 0.0), 3.95, 14.0, 0),
        ],
    )
    j1_motor = dict(
        Name="J1_14HS13_Motor",
        Color=MOTOR_DARK,
        Density=4100,
        Shapes=[
            rrect("j1_motor_body", (0.0, 0.0, 0.0), (34.0, 35.0, 35.0), 0, 3.0),
            cyl("j1_motor_rear_boss", (17.9, 0.0, 0.0), 11.0, 2.0, 0),
        ],
    )
    j1_encoder = dict(
        Name="J1_RearEncoder",
        Color=ENCODER_BLUE,
        Density=1800,
        Shapes=[rrect("j1_enc_body", (0.0, 0.0, 0.0), (9.5, 28.0, 28.0), 0, 2.5)],
    )
    j1_drive_miter = dict(
        Name="J1_DriveMiter_24T",
        Color=GEAR_STEEL,
        Density=7850,
        Shapes=[
            cyl("j1_miter_head", (0.0, 0.0, 0.0), 11.0, 9.0, 0),
            cyl("j1_miter_hub", (8.0, 0.0, 0.0), 7.8, 7.5, 0),
        ],
    )
    j1_output_miter = dict(
        Name="J1_OutputMiter_24T",
        Color=GEAR_STEEL,
        Density=7850,
        Shapes=[tube("j1_out_miter", (0.0, 0.0, 0.0), 15.8, 10.5, 7.15, 2)],
    )
    j1_pivot_shaft = dict(
        Name="J1_TurretPivotShaft",
        Color=GEAR_STEEL,
        Density=7850,
        Shapes=[
            cyl("j1_pivot_core", (0.0, 0.0, 0.0), 6.95, 23.90, 2),
            cyl("j1_pivot_flange", (0.0, 0.0, 10.0), 18.5, 3.80, 2),
        ],
    )
    j1_bolt = make_bolt_part("J1_M3x12Bolt", 2.70, 3.0, 1.45, 12.0, 0, 1)

    # =========================================================================
    # 2. J6 WRIST ROLL DRIVE PARTS (WristPitch frame = [188, 82, 295] mm)
    # =========================================================================
    # Notice WristCover sits at local X=[-20,20], Y=[9,20], Z=[-20,20].
    # Keep pivot cheek at Y=[0.0, 8.90] and forward gear/motor saddle at X >= 20.5 (or Z >= 20.5)!
    j6_bulkhead_holes = [((33.8, 10.0, 31.5), 5.20)] + [
        ((33.8, 10.0 + sy * 8.0, 31.5 + sz * 8.0), 1.15) for sy in (-1, 1) for sz in (-1, 1)
    ]
    wrist_pitch_housing = dict(
        Name="WristPitch_J6Housing",
        Color=SLATE,
        Density=2700,
        Shapes=[
            # Light J5 pivot cheek extending to X=22.0 at Y=[0, 6.5] to bridge cleanly into wp_j6_rear_wall while clearing WristCover (Y>=9.0)
            rrect("wp_j5_cheek", (4.0, 3.25, 0.0), (36.0, 6.50, 26.0), 1, 5.5),
            cut_cyl("wp_cheek_pocket", (-5.0, 3.25, 0.0), 5.5, 10.0, 1),
            # Rear gearhead bridge (X=[21.0, 28.0]) + front output plate (X=[41.5, 43.3]) + bottom spine (Z=[-14.0, -12.2])
            rrect("wp_j6_rear_wall", (24.5, 10.0, 3.0), (7.00, 20.0, 34.0), 0, 4.0,
                  holes=[((24.5, 10.0, 0.0), 4.20), ((24.5, 10.0, 15.8), 2.10)]),
            rrect("wp_j6_front_plate", (42.4, 10.0, 3.0), (1.80, 20.0, 34.0), 0, 4.0,
                  holes=[((42.4, 10.0, 0.0), 4.20), ((42.4, 10.0, 15.8), 2.10)]),
            box("wp_j6_bottom_spine", (32.15, 10.0, -13.1), (22.3, 18.0, 1.8)),
            # Slim outer side cheek rails outside Y=[-2.6, +22.6] gear envelope connecting up to motor plate
            box("wp_j6_rail_neg_y", (28.2, -3.6, 5.0), (14.4, 1.4, 34.0)),
            box("wp_j6_rail_pos_y", (28.2, 23.6, 5.0), (14.4, 1.4, 34.0)),
            box("wp_j6_rail_tie_neg", (24.5, -1.6, 0.0), (7.0, 4.0, 20.0)),
            box("wp_j6_rail_tie_pos", (24.5, 21.6, 0.0), (7.0, 4.0, 20.0)),
            # Upper NEMA-8 (8HS15-0604S) motor bulkhead at X=[32.5, 35.1], Z=[20.8, 41.2]
            rrect("wp_j6_motor_plate", (33.8, 10.0, 31.0), (2.6, 28.6, 20.4), 0, 2.5, holes=j6_bulkhead_holes),
        ],
    )
    # STEPPERONLINE 8HS15-0604S (NEMA 8, 20x20x38.0 mm, 0.080 kg, Ø4 shaft)
    j6_motor = dict(
        Name="J6_8HS15_Motor",
        Color=MOTOR_DARK,
        Density=5100,
        Shapes=[
            rrect("j6_8hs15_body", (0.0, 0.0, 0.0), (38.0, 20.0, 20.0), 0, 2.0),
            cyl("j6_8hs15_pilot", (19.95, 0.0, 0.0), 4.95, 2.0, 0),
            cyl("j6_8hs15_shaft", (24.50, 0.0, 0.0), 1.95, 11.0, 0),
        ],
    )
    j6_encoder = dict(
        Name="J6_RearEncoder",
        Color=ENCODER_BLUE,
        Density=1800,
        Shapes=[rrect("j6_enc_body", (0.0, 0.0, 0.0), (8.0, 20.0, 20.0), 0, 2.0)],
    )
    # Stage-1 + Stage-2 spur train (15T->45T x 15T->40T = 8.00:1, m=0.55 mm; zero solid overlap between shafts/gears/bolts)
    j6_pinion = dict(
        Name="J6_Pinion_15T",
        Color=GEAR_STEEL,
        Density=7850,
        Shapes=[tube("j6_pinion_teeth", (0.0, 0.0, 0.0), 4.05, 3.8, 2.05, 0)],
    )
    j6_inter_gear = dict(
        Name="J6_Intermediate_Gear",
        Color=GEAR_STEEL,
        Density=2700,
        Shapes=[
            cyl("j6_gear_45T", (3.85, 0.0, 0.0), 11.0, 3.8, 0),
            cyl("j6_pinion_15T_2", (-3.05, 0.0, 0.0), 4.00, 4.0, 0),
            cyl("j6_inter_pin", (-0.65, 0.0, 0.0), 1.95, 15.8, 0),
        ],
    )
    j6_output_gear = dict(
        Name="J6_OutputGear_40T",
        Color=GEAR_STEEL,
        Density=2700,
        Shapes=[tube("j6_gear_40T", (0.0, 0.0, 0.0), 11.1, 4.0, 4.05, 0)],
    )
    j6_output_shaft = dict(
        Name="J6_OutputShaft",
        Color=GEAR_STEEL,
        Density=2700,
        Shapes=[
            cyl("j6_shaft_core", (0.50, 0.0, 0.0), 3.95, 21.6, 0),
            cyl("j6_shaft_flange", (11.18, 0.0, 0.0), 8.5, 0.60, 0),
        ],
    )
    j6_bolt = make_bolt_part("J6_M2x6Bolt", 1.85, 2.0, 0.95, 6.0, 0, -1)

    # =========================================================================
    # 3. GRIPPER OPPOSED LEAD-SCREW DRIVE PARTS (ToolCarrier = [232, 92, 295] mm)
    # =========================================================================
    nema11_holes = [((41.0, -69.0, 0.0), 7.20)] + [
        ((41.0 + sx * 11.5, -69.0, sz * 11.5), 1.65) for sx in (-1, 1) for sz in (-1, 1)
    ]
    tool_carrier_yoke = dict(
        Name="ToolCarrier_J6Yoke",
        Color=SLATE,
        Density=1350,
        Shapes=[
            # Light CNC-pocketed ToolCarrier backplate spanning Y=[-53, +53] to anchor both RailCheek rails & -Y motor bridge
            rrect("tc_rear_plate", (2.05, 0.0, 0.0), (4.00, 106.0, 34.0), 0, 3.5),
            cut_box("tc_pocket_pos_y", (2.05, 22.0, 0.0), (6.0, 28.0, 22.0), 0),
            cut_box("tc_pocket_neg_y", (2.05, -22.0, 0.0), (6.0, 28.0, 22.0), 0),
            # Cheek anchor rails stepping forward from X=3.55 to X=21.95 (RightRailCheek/LeftRailCheek begin X=22.0)
            box("tc_cheek_wing_pos", (12.75, 49.0, 0.0), (18.4, 6.0, 32.0)),
            box("tc_cheek_wing_neg", (12.75, -49.0, 0.0), (18.4, 6.0, 32.0)),
            cut_box("tc_wing_cut_pos", (13.5, 49.0, 0.0), (12.0, 8.0, 20.0), 1),
            cut_box("tc_wing_cut_neg", (13.5, -49.0, 0.0), (12.0, 8.0, 20.0), 1),
            # -Y Outrigger Bracket connecting from X=4..9 rail to NEMA 11 motor flange (Y=-67.5..-70.5)
            box("tc_motor_bridge", (6.5, -58.5, 0.0), (5.0, 21.0, 22.0)),
            rrect("tc_nema11_flange", (29.5, -69.0, 0.0), (51.0, 3.0, 28.0), 1, 2.5, holes=nema11_holes),
        ],
    )
    # STEPPERONLINE 11HS12-0674S (NEMA 11, 28x28x31.5 mm, 0.110 kg)
    grip_motor = dict(
        Name="Gripper_11HS12_Motor",
        Color=MOTOR_DARK,
        Density=4450,
        Shapes=[
            rrect("grip_11hs12_body", (0.0, 0.0, 0.0), (28.0, 31.5, 28.0), 1, 2.5),
            cyl("grip_11hs12_pilot", (0.0, 16.75, 0.0), 7.0, 2.2, 1),
            cyl("grip_11hs12_shaft", (0.0, 21.50, 0.0), 2.45, 7.6, 1),
        ],
    )
    grip_encoder = dict(
        Name="Gripper_RearEncoder",
        Color=ENCODER_BLUE,
        Density=1800,
        Shapes=[rrect("grip_enc_body", (0.0, 0.0, 0.0), (28.0, 9.0, 28.0), 1, 2.5)],
    )
    grip_coupler = dict(
        Name="Gripper_JawCoupler",
        Color=COUPLER_AL,
        Density=2700,
        Shapes=[tube("grip_coupler_body", (0.0, 0.0, 0.0), 8.8, 13.8, 3.05, 1)],
    )
    # DIN 103 Tr8x2 L/R Opposed Lead Screw:
    # - Threaded center spans Y=[-44.8, +44.8] with R=3.95 (< 4.05 bore of JawLeft/JawRight)
    # - Turned Ø6 journals at both ends span [-61.95,-44.8] and [+44.8,+53.5] with R=2.95 (< 3.15 bore of EndCheek)
    grip_leadscrew = dict(
        Name="Gripper_Tr8x2_LeadScrew",
        Color=GEAR_STEEL,
        Density=4430,
        Shapes=[
            cyl("tr8_thread_body", (0.0, 0.0, 0.0), 3.95, 89.6, 1),
            cyl("tr8_journal_neg", (0.0, -52.50, 0.0), 2.95, 15.8, 1),
            cyl("tr8_journal_pos", (0.0, 49.05, 0.0), 2.95, 8.9, 1),
        ],
    )
    grip_nut = dict(
        Name="Gripper_Tr8_FlangeNut",
        Color=BRASS,
        Density=8500,
        Shapes=[tube("tr8_bronze_nut", (0.0, 0.0, 0.0), 7.5, 5.4, 4.02, 1)],
    )
    grip_bolt = make_bolt_part("Gripper_M3x8Bolt", 2.70, 2.5, 1.45, 8.0, 1, -1)

    return [
        base_housing, j1_pg19, j1_motor, j1_encoder, j1_drive_miter, j1_output_miter, j1_pivot_shaft, j1_bolt,
        wrist_pitch_housing, j6_motor, j6_encoder, j6_pinion, j6_inter_gear, j6_output_gear, j6_output_shaft, j6_bolt,
        tool_carrier_yoke, grip_motor, grip_encoder, grip_coupler, grip_leadscrew, grip_nut, grip_bolt,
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
    files = {p["Name"]: rel(CAD / f"J16G_{p['Name']}.SLDPRT") for p in parts}

    # Subassembly 1: J1 Base Drive (Base local frame = World [0,0,0])
    j1_instances = [
        inst("Base_J1Housing", "Base_J1Housing", "", (0.0, 0.0, 0.0), "Anchor", "Base", False),
        inst("J1_PG19_Gearbox", "J1_PG19_Gearbox", "Base_J1Housing", (75.95, 0.0, 23.5), "Mount", "Base"),
        inst("J1_14HS13_Motor", "J1_14HS13_Motor", "J1_PG19_Gearbox", (110.90, 0.0, 23.5), "Mount", "Base"),
        inst("J1_RearEncoder", "J1_RearEncoder", "J1_14HS13_Motor", (134.65, 0.0, 23.5), "Mount", "Base"),
        inst("J1_DriveMiter_24T", "J1_DriveMiter_24T", "J1_PG19_Gearbox", (21.50, 0.0, 23.5), "Mount", "Base"),
        inst("J1_OutputMiter_24T", "J1_OutputMiter_24T", "Base_J1Housing", (0.0, 0.0, 23.5), "Mount", "Turret"),
        inst("J1_TurretPivotShaft", "J1_TurretPivotShaft", "J1_OutputMiter_24T", (0.0, 0.0, 29.95), "Mount", "Turret"),
        *[
            inst(f"J1_M3Bolt_{i+1}", "J1_M3x12Bolt", "Base_J1Housing", (51.95, sy * 13.0, 23.5 + sz * 13.0), "Mount", "Base")
            for i, (sy, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)))
        ],
    ]

    # Subassembly 2: J6 Wrist Roll Drive (WristPitch local frame = [188, 82, 295] mm)
    j6_instances = [
        inst("WristPitch_J6Housing", "WristPitch_J6Housing", "", (0.0, 0.0, 0.0), "Anchor", "WristPitch", False),
        inst("J6_8HS15_Motor", "J6_8HS15_Motor", "WristPitch_J6Housing", (13.00, 10.0, 31.5), "Mount", "WristPitch"),
        inst("J6_RearEncoder", "J6_RearEncoder", "J6_8HS15_Motor", (-10.05, 10.0, 31.5), "Mount", "WristPitch"),
        inst("J6_Pinion_15T", "J6_Pinion_15T", "J6_8HS15_Motor", (39.40, 10.0, 31.5), "Mount", "WristPitch"),
        inst("J6_Intermediate_Gear", "J6_Intermediate_Gear", "WristPitch_J6Housing", (35.55, 10.0, 15.8), "Mount", "WristPitch"),
        inst("J6_OutputGear_40T", "J6_OutputGear_40T", "WristPitch_J6Housing", (32.50, 10.0, 0.0), "Mount", "WristPitch"),
        inst("J6_OutputShaft", "J6_OutputShaft", "J6_OutputGear_40T", (32.50, 10.0, 0.0), "Mount", "ToolCarrier"),
        *[
            inst(f"J6_M2Bolt_{i+1}", "J6_M2x6Bolt", "WristPitch_J6Housing", (35.15, 10.0 + sy * 8.0, 31.5 + sz * 8.0), "Mount", "WristPitch")
            for i, (sy, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)))
        ],
    ]

    # Subassembly 3: Gripper Opposed Lead-Screw Drive (ToolCarrier local frame = [232, 92, 295] mm)
    grip_instances = [
        inst("ToolCarrier_J6Yoke", "ToolCarrier_J6Yoke", "", (0.0, 0.0, 0.0), "Anchor", "ToolCarrier", False),
        inst("Gripper_11HS12_Motor", "Gripper_11HS12_Motor", "ToolCarrier_J6Yoke", (41.0, -86.75, 0.0), "Mount", "ToolCarrier"),
        inst("Gripper_RearEncoder", "Gripper_RearEncoder", "Gripper_11HS12_Motor", (41.0, -107.05, 0.0), "Mount", "ToolCarrier"),
        inst("Gripper_JawCoupler", "Gripper_JawCoupler", "Gripper_11HS12_Motor", (41.0, -60.00, 0.0), "Mount", "ToolCarrier"),
        inst("Gripper_Tr8x2_LeadScrew", "Gripper_Tr8x2_LeadScrew", "Gripper_JawCoupler", (41.0, 0.0, 0.0), "Mount", "ToolCarrier"),
        inst("Gripper_Tr8_Nut_L", "Gripper_Tr8_FlangeNut", "Gripper_Tr8x2_LeadScrew", (41.0, 24.15, 0.0), "Mount", "JawLeft"),
        inst("Gripper_Tr8_Nut_R", "Gripper_Tr8_FlangeNut", "Gripper_Tr8x2_LeadScrew", (41.0, -24.15, 0.0), "Mount", "JawRight"),
        *[
            inst(f"Gripper_M3Bolt_{i+1}", "Gripper_M3x8Bolt", "ToolCarrier_J6Yoke", (41.0 + sx * 11.5, -67.00, sz * 11.5), "Mount", "ToolCarrier")
            for i, (sx, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1)))
        ],
    ]

    # Inherit full J345 WholeArm, replacing legacy Base, WristPitch, ToolCarrier, GripperServo, MotorCoupling, OpposedLeadScrew
    j345_layout = json.loads((J345 / "source" / "j345_layout.json").read_text(encoding="utf-8-sig"))
    replaced_whole_names = {
        "Base",
        "WristPitch",
        "ToolCarrier",
        "GripperServo",
        "MotorCoupling",
        "OpposedLeadScrew",
    }
    whole_arm = []
    for item in j345_layout["WholeArm"]:
        if item["Name"] in replaced_whole_names:
            continue
        entry = copy.deepcopy(item)
        src = res(item["File"]).resolve()
        if item["File"].endswith(".SLDASM"):
            # Keep J2, J3, J4, J5 subassemblies pointing directly at their authoritative stage directories
            entry["File"] = rel(src)
        else:
            dst = CAD / "arm-parts" / src.name
            if not dst.exists():
                shutil.copy2(src, dst)
            entry["File"] = rel(dst)
        whole_arm.append(entry)

    whole_arm.extend([
        dict(Name="J1 Base Drive Subassembly", File=rel(CAD / "J1_Base_Drive.SLDASM"), Transform=id_pose((0.0, 0.0, 0.0))),
        dict(Name="J6 Wrist Drive Subassembly", File=rel(CAD / "J6_Wrist_Drive.SLDASM"), Transform=id_pose((188.0, 82.0, 295.0))),
        dict(Name="Gripper LeadScrew Drive Subassembly", File=rel(CAD / "Gripper_LeadScrew_Drive.SLDASM"), Transform=id_pose((232.0, 92.0, 295.0))),
    ])

    # Explicit genuine thread engagements ONLY (M3/M2 mounting bolts & gearboxes/housings)
    thread_pairs = [
        *[ [f"J1_M3Bolt_{i}", "Base_J1Housing"] for i in range(1, 5) ],
        *[ [f"J1_M3Bolt_{i}", "J1_PG19_Gearbox"] for i in range(1, 5) ],
        *[ [f"J6_M2Bolt_{i}", "WristPitch_J6Housing"] for i in range(1, 5) ],
        *[ [f"J6_M2Bolt_{i}", "J6_8HS15_Motor"] for i in range(1, 5) ],
        *[ [f"Gripper_M3Bolt_{i}", "ToolCarrier_J6Yoke"] for i in range(1, 5) ],
        *[ [f"Gripper_M3Bolt_{i}", "Gripper_11HS12_Motor"] for i in range(1, 5) ],
    ]

    world_checks = [
        *[
            dict(
                Name=item["Name"],
                Part=item["Part"],
                Transform=id_pose((item["Position"][0] * 1000.0, item["Position"][1] * 1000.0, item["Position"][2] * 1000.0)),
            )
            for item in j1_instances
        ],
        *[
            dict(
                Name=item["Name"],
                Part=item["Part"],
                Transform=id_pose((item["Position"][0] * 1000.0 + 188.0, item["Position"][1] * 1000.0 + 82.0, item["Position"][2] * 1000.0 + 295.0)),
            )
            for item in j6_instances
        ],
        *[
            dict(
                Name=item["Name"],
                Part=item["Part"],
                Transform=id_pose((item["Position"][0] * 1000.0 + 232.0, item["Position"][1] * 1000.0 + 92.0, item["Position"][2] * 1000.0 + 295.0)),
            )
            for item in grip_instances
        ],
    ]

    export_parts = [p["Name"] for p in parts]
    export_densities = {p["Name"]: p["Density"] for p in parts}

    vendor_specs = {
        "J1": {
            "MotorGearbox": "STEPPERONLINE 14HS13-0804S-PG19 (NEMA 14, 19.19:1 planetary + 1:1 miter)",
            "GearRatioPlanetary": 19.19,
            "BevelStageRatio": 1.00,
            "TotalRatio": 19.19,
            "Efficiency": 0.77,
            "MotorHoldingNm": 0.18,
            "PeakMotorTorqueNm": 0.144,
            "OutputLimitNm": 3.00,
            "GearboxMaxPermissibleNm": 3.00,
            "GearboxMomentPermissibleNm": 5.00,
            "MotorGearboxMassKg": 0.320,
            "MiterBevelAndShaftMassKg": 0.088,
            "EncoderMassKg": 0.025,
            "FrameMm": "35 x 35",
            "StackLengthMm": {"MiterCoupling": 25.0, "Gearbox": 35.8, "Motor": 34.0, "Encoder": 9.5},
            "RotorInertiaKgM2": 3.4e-6,
            "TorqueConstantNmPerA": 0.225,
            "RatedCurrentA": 0.80,
            "PhaseResistanceOhm": 6.8,
        },
        "J6": {
            "Motor": "STEPPERONLINE 8HS15-0604S (NEMA 8, 20x20x38 mm) + 8.00:1 2-stage spur",
            "GearTrain": "m=0.55 mm hardened steel 2-stage spur (15T->45T x 15T->40T)",
            "TotalRatio": 8.00,
            "Efficiency": 0.86,
            "MotorHoldingNm": 0.040,
            "PeakMotorTorqueNm": 0.032,
            "OutputLimitNm": 0.275,
            "MotorMassKg": 0.080,
            "EncoderAndGearTrainMassKg": 0.049,
            "FrameMm": "20 x 20",
            "StackLengthMm": {"Motor": 38.0, "Encoder": 8.0, "SpurBay": 18.0},
            "RotorInertiaKgM2": 1.1e-6,
            "TorqueConstantNmPerA": 0.067,
            "RatedCurrentA": 0.60,
            "PhaseResistanceOhm": 10.0,
        },
        "Gripper": {
            "Motor": "STEPPERONLINE 11HS12-0674S (NEMA 11, 28x28x31.5 mm direct drive)",
            "Screw": "DIN 103 Tr8x2 L/R opposed trapezoidal screw (4.0 mm/rev total closing, lambda=5.2 deg, self-locking dry/bronze)",
            "LeadMPerTurn": 0.004,
            "Efficiency": 0.35,
            "MotorHoldingNm": 0.070,
            "PeakMotorTorqueNm": 0.056,
            "TotalForceLimitN": 28.0,
            "MotorMassKg": 0.110,
            "ScrewNutsCouplerEncoderMassKg": 0.087,
            "FrameMm": "28 x 28",
            "StackLengthMm": {"Encoder": 9.0, "Motor": 31.5, "Coupler": 14.0, "ActiveScrew": 89.6},
            "RotorInertiaKgM2": 9.0e-7,
            "TorqueConstantNmPerA": 0.104,
            "RatedCurrentA": 0.67,
            "PhaseResistanceOhm": 5.6,
        },
        "VendorSources": [
            "https://www.omc-stepperonline.com/nema-14-stepper-motor-bipolar-l-34mm-w-gear-ratio-19-1-planetary-gearbox-14hs13-0804s-pg19",
            "https://www.omc-stepperonline.com/nema-8-bipolar-1-8deg-4ncm-5-67oz-in-0-6a-10v-20x20x38mm-4-wires-8hs15-0604s",
            "https://www.omc-stepperonline.com/nema-11-bipolar-1-8deg-7ncm-9-9oz-in-0-67a-3-8v-28x28x32mm-4-wires-11hs12-0674s",
        ],
        "EngineeringNotes": [
            "J1 bevel stage (24T 1:1), J6 2-stage spur stage (15T->45T x 15T->40T, m=0.55 mm), and compact rear encoders are custom integrated mechanical assemblies pairing with standard catalog motors.",
            "DIN 103 Tr8x2 L/R screw self-locking (helix angle 5.2 deg < sliding friction angle 8.2-9.4 deg) applies under dry/medium-friction bronze contact; boundary-lubricated grease must be evaluated separately if vibration holding is required.",
            "Distal lightweighting: ToolCarrier_J6Yoke uses PA12-CF15 carbon-fiber reinforced nylon (1350 kg/m^3, ~25.6 g) and Gripper_Tr8x2_LeadScrew uses Ti-6Al-4V (4430 kg/m^3, ~22.6 g) to save 42.9 g at the end effector so J2 continuous motor RMS stays safely < 0.200 N*m."
        ],
    }

    layout = dict(
        Parts=parts,
        Files=files,
        Subassemblies=[
            dict(File="J1_Base_Drive.SLDASM", Instances=j1_instances),
            dict(File="J6_Wrist_Drive.SLDASM", Instances=j6_instances),
            dict(File="Gripper_LeadScrew_Drive.SLDASM", Instances=grip_instances),
        ],
        WholeArm=whole_arm,
        WorldChecks=world_checks,
        ThreadPairs=thread_pairs,
        ExportGeometryParts=export_parts,
        ExportPartDensities=export_densities,
        Specs=vendor_specs,
    )
    (SOURCE / "j16g_layout.json").write_text(json.dumps(layout, indent=2) + "\n", encoding="utf-8")
    print(f"Prepared j16g_layout.json: {len(parts)} new native parts, 3 subassemblies, {len(whole_arm)} WholeArm components.")


if __name__ == "__main__":
    main()
