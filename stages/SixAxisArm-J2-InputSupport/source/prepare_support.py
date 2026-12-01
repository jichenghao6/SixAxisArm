"""Generate the independent 8 mm input shaft and its SolidWorks assembly layout."""

import copy
import json
import math
import shutil
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
OLD = ROOT.parent / "SixAxisArm-J2"
SOURCE = ROOT / "source"
CAD = ROOT / "CAD"
CAD.mkdir(exist_ok=True)
(ROOT / "output").mkdir(exist_ok=True)
legacy = json.loads((OLD / "source" / "j2-layout.json").read_text(encoding="utf-8-sig"))
old_parts = {part["Name"]: part for part in legacy["Parts"]}
keep = [item for item in legacy["Instances"]
        if item["Name"] not in ("GearmotorEnvelope", "GearmotorSpindle", "DriverPulley")
        and not item["Name"].startswith("ServoBolt_")]
center_mm = 1000 * next(item["Position"][1] for item in legacy["Instances"] if item["Name"] == "DriverPulley")
belt_mm = 1000 * old_parts["DriverPulley"]["Shapes"][0]["Center"][2]
identity = legacy["Instances"][0]["Rotation"]
steel, alloy, orange = [.61,.66,.72], [.23,.36,.48], [.91,.33,.10]
front_mid, rear_mid = -68.05, -87.05


def mm(values):
    return [round(value/1000, 12) for value in values]


def shape(name, kind, center, size, axis=2, holes=()):
    return dict(Name=name, Kind=kind, Center=mm(center), Size=mm(size), Axis=axis,
                Holes=[dict(Center=mm(point), Radius=radius/1000) for point, radius in holes])


def tube(name, outside, inside, back, front):
    return shape(name,"Tube",(0,0,(front+back)/2),(outside,front-back,inside))


def cylinder(name, radius, back, front):
    return shape(name,"Cylinder",(0,0,(front+back)/2),(radius,front-back))


def block(name, kind, lower, upper, holes=()):
    return shape(name,kind,tuple((a+b)/2 for a,b in zip(lower,upper)),
                 tuple(b-a for a,b in zip(lower,upper)),holes=holes)


def cut_cylinder(name, radius, back, front):
    return shape(name,"CutCylinder",(0,0,(front+back)/2),(radius,front-back))


def part(name, material, density, *shapes):
    return dict(Name=name, Color=material, Density=density, Shapes=shapes)


bolt_centers = [(x,y,0) for x in (-15.5,15.5) for y in (-15.5,15.5)]
carrier = part("InputCarrier",alloy,2700,
    block("Flange_four_M3_tap_cores","Box",(-21.5,-21.5,-75),(21.5,21.5,-70),
          [((0,0,0),8.025)]+[(point,1.25) for point in bolt_centers]),
    tube("Two_coaxial_D16_seats",9.8,8.025,-91,-64.25),
    tube("Inner_housing_shoulders",8.20,7.05,-84.55,-70.55),
    cut_cylinder("Front_snap_ring_groove",8.43,-65.55,-64.75),
    cut_cylinder("Rear_snap_ring_groove",8.43,-90.55,-89.75))
shaft = part("IndependentInputShaft",steel,7800,
    cylinder("Pulley_stub_and_front_D8_journal",4,-70.62,-50.025),
    cylinder("Center_shoulder_D10",5,-84.55,-70.55),
    cylinder("Rear_D8_journal_and_coupling_stub",4,-100.55,-84.45),
    block("Keyseat_2mm_width","CutBox",(-1.02,2.95,-62.2),(1.02,5.2,-51.1)),
    cut_cylinder("Axial_M4_tap_core",1.65,-56.5,-49.9))

driver = copy.deepcopy(old_parts["DriverPulley"])
driver["Name"] = "KeyedDriver15T"
driver["Shapes"][-1]["Size"][0] = .0066
driver["Shapes"][-1]["Name"] = "Keyed_hub_D13p2"
driver["Shapes"].append(block("Pulley_keyway","CutBox",(-1.02,3.65,-64.1),(1.02,5.02,-49.9)))

# An open snap ring fits the annular groove and leaves the bearing serviceable.
angle = [math.radians(36)+i*math.radians(288)/44 for i in range(45)]
clip_outline = [(radius*math.cos(a),radius*math.sin(a),0)
                for radius,angles in [(8.36, angle),(7.05, reversed(angle))] for a in angles]
clip = shape("Internal_C_ring_outline","Profile",(0,0,0),(0,.72))
clip["Contours"] = [[mm(v) for v in clip_outline]]
key = shape("Parallel_key_2_by_2_by_10","Profile",(0,0,-56.65),(0,10))
key["Contours"] = [[mm((x,y,0)) for x,y in ((-1,2.98),(1,2.98),(1,4.98),(-1,4.98))]]

hub_specs = [
    part("OldhamDrivenHub",alloy,2700,
        tube("Driven_clamp_hub_D22_bore8",11,4.04,-101,-93),
        block("Front_X_tongue","Box",(-9.1,-2.9,-103.36),(9.1,2.9,-100.92)),
        block("Hub_radial_split","CutBox",(3.75,-.42,-101.03),(11.5,.42,-92.9)),
        shape("Clamp_bolt_clearance","CutCylinder",(7.7,4.3,-96.9),(1.55,8),axis=1),
        shape("Clamp_bolt_head_access","CutCylinder",(7.7,9.3,-96.9),(2.30,5.4),axis=1),
        shape("Opposite_ear_M3_core","CutCylinder",(7.7,-4.3,-96.9),(1.25,8),axis=1)),
    part("OldhamCrossDisk",[.16,.66,.70],1410,
        cylinder("Replaceable_polymer_disk_D21",10.5,-109,-101),
        block("Front_X_slot","CutBox",(-11,-3.05,-103.55),(11,3.05,-100.95)),
        block("Rear_Y_slot","CutBox",(-3.05,-11,-109.05),(3.05,11,-106.45))),
    part("OldhamDrivingHub",alloy,2700,
        tube("Driving_clamp_hub_D22_bore8",11,4.04,-118,-109),
        block("Rear_Y_tongue","Box",(-2.9,-9.1,-109.08),(2.9,9.1,-106.64)),
        block("Hub_radial_split","CutBox",(3.75,-.42,-118.1),(11.5,.42,-108.97)),
        shape("Clamp_bolt_clearance","CutCylinder",(7.7,4.3,-114.2),(1.55,8),axis=1),
        shape("Clamp_bolt_head_access","CutCylinder",(7.7,9.3,-114.2),(2.30,5.4),axis=1),
        shape("Opposite_ear_M3_core","CutCylinder",(7.7,-4.3,-114.2),(1.25,8),axis=1)),
]

new_parts = [
    carrier, shaft, driver,
    part("Bearing688Envelope",steel,7800,tube("D8_D16_W5_catalog_envelope",8,4,-2.5,2.5)),
    part("InputSnapRing",steel,7800,clip),
    part("PulleySpacer",steel,7800,tube("Front_inner_ring_spacer",5.05,4.025,-65.55,-63.95)),
    part("CouplerSpacer",steel,7800,tube("Rear_inner_ring_spacer",5.05,4.025,-93,-89.55)),
    part("PulleyKey2x2",steel,7800,key),
    part("AxialWasher",steel,7800,tube("D12_pulley_end_washer",6,2.1,-50.025,-49.025)),
    part("LowHeadM4",steel,7800,
         cylinder("M4_shank",1.96,-54.7,-48.97),cylinder("Low_profile_head",3.4,-49.025,-47.65)),
    part("Carrier_M3x8",steel,7800,
         cylinder("M3x8_shank",1.46,-8,.05),shape("M3_head","Hex",(0,0,1),(2.50,2.0))),
    part("ClampM3",steel,7800,
         cylinder("M3_clamp_shank",1.46,-10,.05),cylinder("Low_head_D4p5",2.25,-.015,1.9)),
    *hub_specs,
    part("ReducerOutputGauge",[.71,.44,.20],7800,
         cylinder("Reducer_output_D8_reference_shaft",4,-128,-109.34),
         cylinder("Mount_side_reference_collar",5.6,-128,-123.5)),
]

added = []


def place(name, kind, parent, role="FixedMount", position=(0,center_mm,0), rotation=None):
    added.append(dict(Name=name, Part=kind, Parent=parent, Position=mm(position),
                      Rotation=identity if rotation is None else rotation, Role=role))


holder = "InputCarrier"
rotor = "SupportedInput"
place(holder,holder,"MotorPlate")
place("FrontInputBearing","Bearing688Envelope",holder,position=(0,center_mm,front_mid))
place("RearInputBearing","Bearing688Envelope",holder,position=(0,center_mm,rear_mid))
place("FrontInputRing","InputSnapRing",holder,position=(0,center_mm,-65.15))
place("RearInputRing","InputSnapRing",holder,position=(0,center_mm,-90.15))
place(rotor,"IndependentInputShaft",holder,"IndependentPivot")
for name in ("KeyedDriver15T","PulleyKey2x2","PulleySpacer","CouplerSpacer","AxialWasher","LowHeadM4",
             "OldhamDrivenHub","OldhamCrossDisk","OldhamDrivingHub","ReducerOutputGauge"):
    place(name,name,rotor)
for i,(x,y,_) in enumerate(bolt_centers,1):
    place(f"CarrierBolt_{i}","Carrier_M3x8",holder,position=(x,center_mm+y,-66))
turn_to_y = [1,0,0,0,0,-1,0,1,0]
for i,z in enumerate((-96.9,-114.2),1):
    place(f"HubClamp_{i}","ClampM3",rotor,position=(7.7,center_mm+6.60,z),rotation=turn_to_y)

reused = sorted({item["Part"] for item in keep})
for name in reused:
    local = CAD / f"ID_{name}.SLDPRT"
    if not local.exists():
        shutil.copy2(OLD / "CAD" / f"J2_{name}.SLDPRT", local)

data = dict(Parts=list(new_parts), Instances=keep+added, Reused=reused,
            Added=[item["Name"] for item in added],
            DriverCenterMm=center_mm, BeltPlaneMm=belt_mm,
            FrontBearingCenterMm=front_mid, RearBearingCenterMm=rear_mid,
            SlotTravelMm=1.6)
(SOURCE / "support_layout.json").write_text(json.dumps(data,indent=2)+"\n",encoding="utf-8")
print(f"{len(new_parts)} new part designs, {len(reused)} reused designs, {len(keep+added)} installed components")
