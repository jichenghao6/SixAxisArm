"""Set the J1 and upper-arm interfaces and prepare native component references."""

import json
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "source"
LEGACY = ROOT.parents[1] / "detail" / "native"


def holes(positions, radius):
    return [dict(Center=p, Radius=radius) for p in positions]


def shape(name, kind, center, size, axis=2, radius=0, bores=()):
    return dict(Name=name, Kind=kind, Center=center, Size=size, Axis=axis,
                Radius=radius, Holes=list(bores))


def part(name, density, color, *shapes):
    return dict(Name=name, Density=density, Color=color, Shapes=shapes)


def transform(translation, rotation=None):
    if rotation is None:
        rotation = [[1,0,0],[0,1,0],[0,0,1]]
    return [rotation[row][col] for col in range(3) for row in range(3)] + list(translation) + [1,0,0,0]


with (SOURCE/"j2-layout.json").open(encoding="utf-8") as file:
    shoulder = json.load(file)
shoulder_origin = shoulder["ShoulderWorldOriginM"]
module_rotation = shoulder["ModuleToArmRotation"]
yaw_origin = [0, 0, .042]
yaw_hole_centers = [(x,y,0) for x in (-.017,.017) for y in (-.014,.014)]
arm_hole_centers = [(x,0,z) for x in (-.010,.010) for z in (.044,.066)]

parts = [
    part("J1_J2RelievedMountDisk",2700,[.15,.19,.23],
         shape("Yaw_rotor_and_M5_tap_cores","Cylinder",[0,0,.013],[.044,.026],
               bores=holes(yaw_hole_centers,.0021)),
         shape("Shoulder_frame_rear_relief","CutBox",[0,-.03875,.0184],[.120,.0425,.0232]),
         shape("Motor_plate_end_relief","CutBox",[0,-.05025,.016],[.120,.0195,.028])),
    part("UpperArm_J2Interface",1400,[.88,.32,.085],
         shape("Lapped_upper_arm_web","RoundRect",[0,.01675,.085],[.046,.0135,.154],
               axis=1,radius=.007,bores=holes(arm_hole_centers,.00165)),
         shape("J3_Pilot","Cylinder",[0,.013,.170],[.023,.022],axis=1)),
    part("J1_M5x14MountBolt",7800,[.59,.62,.66],
         shape("M5x14_shank","Cylinder",[0,0,-.007],[.00248,.0142]),
         shape("M5_hex_head","Hex",[0,0,.00165],[.0046,.0035])),
    part("J2_M4WebBolt",7800,[.59,.62,.66],
         shape("M4x20_shank","Cylinder",[0,0,-.0099],[.00195,.0200]),
         shape("M4_hex_head","Hex",[0,0,.0014],[.00355,.0030])),
]

cad_paths = ROOT/"CAD"/"parts"
components = []
new_instances = []


def add(name, filename, matrix):
    components.append(dict(Name=name, File=filename, Transform=matrix))


for instance in json.loads((SOURCE/"legacy-instances.json").read_text(encoding="utf-8")):
    if instance["Group"] in ("Turret","UpperArm"):
        continue
    name = "D_"+instance["Part"]+".SLDPRT"
    target = cad_paths/name
    if not target.exists():
        shutil.copy2(LEGACY/name,target)
    add(instance["Name"],"parts/"+name,instance["Transform"])

add("J1 mounting disk","parts/J1_J2RelievedMountDisk.SLDPRT",transform(yaw_origin))
new_instances.append(dict(Name="J1_J2RelievedMountDisk",Group="Turret",Transform=transform(yaw_origin)))
add("Detailed J2 shoulder","../../SixAxisArm-J2/CAD/SixAxisArm_J2.SLDASM",
    transform(shoulder_origin,module_rotation))
add("Updated upper arm","parts/UpperArm_J2Interface.SLDPRT",transform(shoulder_origin))
new_instances.append(dict(Name="UpperArm_J2Interface",Group="UpperArm",Transform=transform(shoulder_origin)))
for n,(x,y,_) in enumerate(yaw_hole_centers,1):
    pose = transform([x,y,.074])
    add("J1 mount bolt "+str(n),"parts/J1_M5x14MountBolt.SLDPRT",pose)
    new_instances.append(dict(Name="J1_M5x14MountBolt",Group="Turret",Transform=pose))

# Seat the four heads on the rear of the 10 mm J2 tongue and reach the new web.
backward = [[1,0,0],[0,0,-1],[0,1,0]]
for n,(x,_,z) in enumerate(arm_hole_centers,1):
    pose = transform([x,shoulder_origin[1],shoulder_origin[2]+z],backward)
    add("J2 arm bolt "+str(n),"parts/J2_M4WebBolt.SLDPRT",pose)
    new_instances.append(dict(Name="J2_M4WebBolt",Group="UpperArm",Transform=pose))

mount_candidates=[]
for item in shoulder["Instances"]:
    rotation=[[sum(module_rotation[i][k]*item["Rotation"][3*j+k] for k in range(3))
               for j in range(3)] for i in range(3)]
    position=[shoulder_origin[i]+sum(module_rotation[i][k]*item["Position"][k] for k in range(3))
              for i in range(3)]
    mount_candidates.append(dict(Name=item["Name"],
        File="../../SixAxisArm-J2/CAD/J2_"+item["Part"]+".SLDPRT",
        Transform=transform(position,rotation)))

interface = dict(Parts=parts,Components=components,NewInstances=new_instances,MountCandidates=mount_candidates,
                 ShoulderOrigin=shoulder_origin,YawOrigin=yaw_origin,
                 ModuleToArmRotation=module_rotation)
(SOURCE/"integration-layout.json").write_text(json.dumps(interface,indent=2),encoding="utf-8")
print(f"{len(components)} top-level CAD placements and {len(parts)} updated interface part designs")
