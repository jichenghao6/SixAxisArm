"""Write the dimensioned detailed assembly layout from the validated joint chain."""

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BASE = json.loads((ROOT / "arm-layout.json").read_text(encoding="utf-8"))
OUTPUT = ROOT / "detail"
ALUMINUM = [0.61, 0.66, 0.71]
ORANGE = [0.80, 0.24, 0.055]
DARK = [0.10, 0.13, 0.17]
STEEL = [0.39, 0.43, 0.48]
RUBBER = [0.055, 0.062, 0.073]
IDENTITY = [1, 0, 0, 0, 1, 0, 0, 0, 1]
AXES = {
    "Z": IDENTITY,
    "-Z": [1, 0, 0, 0, -1, 0, 0, 0, -1],
    "Y": [1, 0, 0, 0, 0, -1, 0, 1, 0],
    "-Y": [1, 0, 0, 0, 0, 1, 0, -1, 0],
    "X": [0, 0, -1, 0, 1, 0, 1, 0, 0],
    "-X": [0, 0, 1, 0, 1, 0, -1, 0, 0],
}


def metres(values):
    return [round(v / 1000, 10) for v in values]


def shape(name, kind, center, size, axis=2, radius=0, holes=()):
    return dict(Name=name, Kind=kind, Center=metres(center), Size=metres(size),
                Axis=axis, Radius=radius/1000,
                Holes=[dict(Center=metres(pos), Radius=r/1000) for pos, r in holes])


def rounded(name, center, size, radius, axis=2, holes=()):
    return shape(name, "RoundRect", center, size, axis, radius, holes)


def cylinder(name, center, radius, length, axis=2, holes=()):
    return shape(name, "Cylinder", center, (radius, length), axis, holes=holes)


def tube(name, center, outer, length, bore, axis=2):
    return shape(name, "Tube", center, (outer, length, bore), axis)


def face_ring(radius, count, bore, start=0):
    return [((radius*math.cos(start+i*math.tau/count),
              radius*math.sin(start+i*math.tau/count), 0), bore) for i in range(count)]


links = {link["Name"]: link for link in BASE["Links"] if link["Name"] != "Finger"}
for item in links.values():
    if item["Color"][0] > 0.7:
        item["Color"] = ORANGE
links["Base"]["Color"] = DARK
links["ToolCarrier"]["Color"] = DARK
links["WristRoll"]["Color"] = DARK
base_holes = [((x,y,0), 4.5) for x in (-63,63) for y in (-54,54)]
links["Base"]["Shapes"][0] = rounded("Footplate_4x_clearance", (0,0,9), (164,148,18), 12, holes=base_holes)
links["Turret"]["Shapes"][1] = rounded("Shoulder_cast_support", (0,-9,50), (66,46,55), 9)
links["UpperArm"]["Shapes"][1] = rounded("Upper_cast_web", (0,12,85), (46,23,155), 9)
links["Forearm"]["Shapes"][1] = rounded("Forearm_cast_web", (74,12,0), (140,22,34), 9)
links["WristPitch"]["Shapes"][1] = rounded("Pitch_cast_web", (21,10,0), (29,16,23), 5)
links["ToolCarrier"]["Shapes"][1] = rounded("Gripper_backplate", (15,0,0), (14,108,37), 7, axis=0)

parts, positions = [], []


def add_part(name, color, density, material, *shapes):
    parts.append(dict(Name=name, Origin=[0,0,0], Color=color, Density=density,
                      Material=material, Shapes=shapes))


def put(name, part, parent, position, direction="Z", role="Rigid", rotation=None):
    positions.append(dict(Name=name, Part=part, Parent=parent, Position=metres(position),
                          Rotation=AXES[direction] if rotation is None else rotation, Role=role))


add_part("BoltM4", STEEL, 7850, "Steel",
         cylinder("M4_shank", (0,0,-3), 1.95, 6.2),
         shape("M4_hex_head", "Hex", (0,0,1.5), (3.6,3.2)))
add_part("BoltM3", STEEL, 7850, "Steel",
         cylinder("M3_shank", (0,0,-2), 1.45, 4.3),
         shape("M3_hex_head", "Hex", (0,0,1.05), (2.50,2.4)))
add_part("BaseWasher", ALUMINUM, 7850, "Steel", tube("Hardened_washer", (0,0,.7), 8, 1.4, 4.45))
add_part("BaseAnchor", STEEL, 7850, "Steel",
         cylinder("Anchor_shank", (0,0,-7.4), 4, 15),
         shape("Anchor_head", "Hex", (0,0,2), (7.1,4.1)))
for corner, (center, _) in enumerate(base_holes, 1):
    x,y,_ = center
    put("FootWasher"+str(corner), "BaseWasher", "Base", (x,y,18))
    put("FootAnchor"+str(corner), "BaseAnchor", "Base", (x,y,19.4))

add_part("YawSeal", RUBBER, 1150, "Rubber", tube("Dust_seal", (0,0,0), 49, 8, 30.3))
put("YawDustSeal", "YawSeal", "Base", (0,0,36))
add_part("YawTrim", DARK, 2700, "Anodized", tube("Upper_trim_ring", (0,0,0), 45.5, 5.5, 43.9))
put("YawUpperTrim", "YawTrim", "Turret", (0,0,13))

# The joint covers carry real bolt bores in the removable flange.
for label, outer, bolt_circle, count in [("Large",35,28,6),("Medium",27,21,6),("Small",20,15.4,4)]:
    ring = face_ring(bolt_circle, count, 2.15 if label != "Small" else 1.65, math.pi/6)
    add_part(label+"JointCover", DARK, 2150, "Anodized",
             cylinder("Bolted_flange", (0,0,2), outer, 4, holes=ring),
             cylinder("Bearing_cap", (0,0,6.6), outer-10, 5.6),
             cylinder("Center_register", (0,0,10.0), outer-14.5, 2.0))
    add_part(label+"CenterPlug", ALUMINUM, 2700, "Aluminum",
             cylinder("Removable_register_plug", (0,0,0.6), outer-15.5, 1.2))


def joint_cover(label, scale, parent, origin, direction):
    put(label+"Cover", scale+"JointCover", parent, origin, direction)
    put(label+"Plug", scale+"CenterPlug", label+"Cover", (0,0,11), "Z")
    count, radius, bolt = {"Large":(6,28,"BoltM4"),"Medium":(6,21,"BoltM4"),
                           "Small":(4,15.4,"BoltM3")}[scale]
    for index, (center, _) in enumerate(face_ring(radius,count,1,math.pi/6), 1):
        put(label+"Screw"+str(index), bolt, label+"Cover", (center[0],center[1],4))


joint_cover("Shoulder", "Large", "Turret", (0,-23,83), "-Y")
joint_cover("Elbow", "Medium", "Forearm", (0,22,0), "Y")
joint_cover("Wrist", "Small", "WristPitch", (0,20,0), "Y")

add_part("UpperServicePanel", DARK, 2700, "Anodized",
         rounded("Recessed_upper_panel", (0,0,1.45), (124,33,2.9), 4.5,
                 holes=[((x,y,0),1.7) for x in (-51,51) for y in (-10,10)]))
add_part("ForearmServicePanel", DARK, 2700, "Anodized",
         rounded("Recessed_forearm_panel", (0,0,1.45), (110,25,2.9), 4,
                 holes=[((x,y,0),1.7) for x in (-44,44) for y in (-7,7)]))
# Upper plate local X maps to model Z, normal faces -Y.
upper_panel_rotation = [0,0,1,-1,0,0,0,-1,0]
put("UpperSidePanel", "UpperServicePanel", "UpperArm", (0,.5,85), rotation=upper_panel_rotation)
put("ForearmSidePanel", "ForearmServicePanel", "Forearm", (74,23,0), "Y")
for name, px, py in [("Upper",51,10),("Forearm",44,7)]:
    for index, (x,y) in enumerate(((a,b) for a in (-px,px) for b in (-py,py)), 1):
        put(name+"PanelScrew"+str(index), "BoltM3", name+"SidePanel", (x,y,2.9))

add_part("GuideRod", ALUMINUM, 7850, "Polished",
         cylinder("Hardened_ground_6mm_shaft", (0,0,0), 3, 102, 1))
add_part("EndCheek", ALUMINUM, 2700, "Aluminum",
         rounded("Cheek_with_guide_and_screw_bores", (0,0,0), (31,8,36), 4, axis=1,
                 holes=[((-8.5,0,-10),3.15),((-8.5,0,10),3.15),((3.5,0,0),3.15)]))
add_part("LeadScrew", STEEL, 7850, "Polished",
         cylinder("Ground_screw_core", (0,0,0), 2.8, 110, 1),
         *[cylinder("Thread_crest_%02d"%i, (0, y, 0), 3.25, .57, 1)
           for i,y in enumerate(range(-44,45,2),1)])
add_part("DriveCoupler", ALUMINUM, 2700, "Aluminum",
         tube("Motor_flexible_coupling", (0,0,0), 6, 9, 2.7, 1))
add_part("GripperMotor", DARK, 1800, "Anodized",
         rounded("Motor_case", (0,0,11), (24,24,22), 3),
         rounded("Motor_endbell", (0,0,23), (21,21,3), 3),
         cylinder("Drive_shaft", (0,0,-2.65), 2.5, 5.5))

for side, value in (("Left",1),("Right",-1)):
    put(side+"RailCheek", "EndCheek", "ToolCarrier", (37.5,49*value,0))
for side, z in (("Upper",10),("Lower",-10)):
    put(side+"GuideRod", "GuideRod", "ToolCarrier", (29,0,z))
put("OpposedLeadScrew", "LeadScrew", "ToolCarrier", (41,0,0), role="Screw")
put("MotorCoupling", "DriveCoupler", "ToolCarrier", (41,-55,0))
put("GripperServo", "GripperMotor", "ToolCarrier", (41,-60,0), "-Y")

add_part("FingerSlider", ALUMINUM, 2700, "Aluminum",
         rounded("Carriage_with_3_bores", (0,0,0), (25,14,32), 3.3, axis=1,
                 holes=[((-6,0,-10),3.15),((-6,0,10),3.15),((6,0,0),4.05)]))
add_part("JawArm", ALUMINUM, 2700, "Aluminum",
         rounded("Jaw_root_flange", (15,3,0), (5.2,12,24), 2, axis=0,
                 holes=[((0,5,z),1.65) for z in (-7,7)]),
         rounded("Replaceable_jaw_backing", (31,4,0), (35,4.4,17), 1.8, axis=1))
add_part("JawPad", RUBBER, 1150, "Rubber",
         rounded("Grip_pad_body", (31,.35,0), (34,3.3,16), 2, axis=1),
         *[rounded("Grip_rib_%02d"%i, (x,-2.55,0), (2.2,2.9,14), .65, axis=1)
           for i,x in enumerate(range(17,47,4),1)])
add_part("TravelStop", RUBBER, 1150, "Rubber",
         tube("Cushioned_rod_stop", (0,0,0), 5.3, 2, 3.01, 1))
for side, sign in (("Left",1),("Right",-1)):
    slide = "Jaw"+side
    mirror = IDENTITY if sign == 1 else AXES["-Z"]
    put(slide, "FingerSlider", "ToolCarrier", (35,34*sign,0), role="Slide")
    put(side+"JawArm", "JawArm", slide, (0,0,0), rotation=mirror)
    put(side+"JawPad", "JawPad", slide, (0,0,0), rotation=mirror)
    for index, z in enumerate((-7,7),1):
        put(side+"JawFastener"+str(index), "BoltM3", side+"JawArm", (17.6,5,z), "X")
    for index, z in enumerate((-10,10),1):
        put(side+"Stop"+str(index), "TravelStop", "ToolCarrier", (29,44*sign,z))

result = dict(Links=list(links.values()), Joints=BASE["Joints"],
              Fingers=BASE["Fingers"], HardwareParts=parts, Placements=positions)
OUTPUT.mkdir(exist_ok=True)
(OUTPUT/"detail-layout.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
print(f"{len(parts)+len(links)} unique parts, {len(links)+len(positions)} installed components")
