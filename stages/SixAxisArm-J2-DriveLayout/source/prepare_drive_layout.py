"""Place the electric drive on the input-cartridge slide using vendor envelopes."""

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
SUPPORT = ROOT.parent / "SixAxisArm-J2-InputSupport"
INTEGRATED = ROOT.parent / "SixAxisArm-Integrated"
for folder in (CAD/"arm-parts", SOURCE/"geometry", ROOT/"output"):
    folder.mkdir(parents=True,exist_ok=True)
base = json.loads((SUPPORT/"source"/"support_layout.json").read_text(encoding="utf-8-sig"))
machine = json.loads((INTEGRATED/"source"/"integration-layout.json").read_text(encoding="utf-8-sig"))
new = []
all_items = [item for item in base["Instances"] if item["Name"]!="ReducerOutputGauge"]
files = {item["Part"]:rel(SUPPORT/"CAD"/f'ID_{item["Part"]}.SLDPRT') for item in all_items}
slide = [name for name in base["Added"] if name!="ReducerOutputGauge"]
fits = slide.copy()
axis_y = base["DriverCenterMm"]
eye = [1,0,0,0,1,0,0,0,1]
z_to_x = [0,0,-1,0,1,0,1,0,0]
z_to_y = [1,0,0,0,0,-1,0,1,0]
z_reverse = [1,0,0,0,-1,0,0,0,-1]
face = -130.86
tip = face+21.5
gear_rear = face-55
motor_rear = gear_rear-112.1
front_carrier = -75.0
rail_end = face+5
gray, blue, silver, brake = [.23,.29,.35], [.20,.39,.53], [.70,.75,.80], [.49,.29,.15]


def mm(values):
    return [round(value/1000,12) for value in values]


def shape(name,kind,center,size,axis=2,r=.0,holes=(),contours=()):
    return dict(Name=name,Kind=kind,Center=mm(center),Size=mm(size),Axis=axis,Radius=r/1000,
                Holes=[dict(Center=mm(point),Radius=rad/1000) for point,rad in holes],
                Contours=[[mm(p) for p in loop] for loop in contours])


def box(name, lower, upper, *, kind="Box", r=0, holes=()):
    return shape(name,kind,tuple((a+b)/2 for a,b in zip(lower,upper)),
                 tuple(b-a for a,b in zip(lower,upper)),r=r,holes=holes)


def cyl(name,rad,lo,hi,*,xy=(0,0),kind="Cylinder"):
    return shape(name,kind,(*xy,(lo+hi)/2),(rad,hi-lo))


def axial_x(name,rad,lo,hi,*,yz=(0,0),kind="Cylinder"):
    return shape(name,kind,((lo+hi)/2,*yz),(rad,hi-lo),axis=0)


def add_part(name,color,density,*geometry):
    spec=dict(Name=name,Color=color,Density=density,Shapes=geometry)
    new.append(spec)
    files[name]=rel(CAD/f"DL_{name}.SLDPRT")


def place(name,part,parent,pos=(0,axis_y,0),r=eye):
    all_items.append(dict(Name=name,Part=part,Parent=parent,Role="FixedMount",Position=mm(pos),Rotation=r))
    slide.append(name)
    fits.append(name)


# Add four rear-facing M4 tapped bores while preserving the carrier's bearing fits and four M3 slots.
rail_bolts=[(x,y) for x in (-17.5,17.5) for y in (-7.5,7.5)]
carrier=copy.deepcopy(next(part for part in base["Parts"] if part["Name"]=="InputCarrier"))
carrier["Name"]="DriveCarrier"
carrier["Shapes"].extend(cyl(f"Rail_M4_tap_core_{k}",1.65,-75.08,-70.6,xy=xy,kind="CutCylinder")
                         for k,xy in enumerate(rail_bolts,1))
new.append(carrier)
files["DriveCarrier"]=rel(CAD/"DL_DriveCarrier.SLDPRT")
next(item for item in all_items if item["Name"]=="InputCarrier")["Part"]="DriveCarrier"
del files["InputCarrier"]

add_part("SlideRail",blue,2700,
    box("Axial_support_rail",(-4.25,-10.5,rail_end),(4.25,10.5,front_carrier),
        holes=[((0,y,0),2.2) for y in (-7.5,7.5)]))
place("RailLeft","SlideRail","InputCarrier",(-17.5,axis_y,0))
place("RailRight","SlideRail","InputCarrier",(17.5,axis_y,0))

clamp_z=face-15
add_part("GearStopAndLeftJaw",blue,2700,
    box("Gearbox_face_stop_D28_clearance",(-26.5,-26.8,face),(26.5,26.8,rail_end),kind="RoundRect",r=2.5,
        holes=[((0,0,0),14.0)]+[((x,y,0),2.2) for x,y in rail_bolts]),
    box("Integral_left_jaw",(-26,-26.5,face-24),(-21,26.5,face+.15)),
    *[cyl(f"Flush_rail_head_recess_{k}",3.5,face-.10,face+3.15,xy=xy,kind="CutCylinder")
      for k,xy in enumerate(rail_bolts,1)],
    *[axial_x(f"Clamp_tapped_core_{k}",1.65,-26.08,-20.9,yz=(y,clamp_z),kind="CutCylinder")
      for k,y in enumerate((-23.5,23.5),1)])
add_part("RemovableGearJaw",blue,2700,
    box("Removable_right_clamp_jaw",(21,-26.5,face-24),(26,26.5,face-.2)),
    *[axial_x(f"Clamp_through_{k}",2.15,20.9,26.1,yz=(y,clamp_z),kind="CutCylinder")
      for k,y in enumerate((-23.5,23.5),1)])
place("GearStopLeft","GearStopAndLeftJaw","InputCarrier")
place("GearJawRight","RemovableGearJaw","GearStopLeft")

# The gear case and motor are editable fit models from the catalog overall dimensions.
# The separate front stop and jaws use the case envelope without transferring an unverified front bolt pattern.
add_part("MGL17G5_Housing",gray,2700,
    box("MGL17_G5_42x42x55_envelope",(-21,-21,gear_rear),(21,21,face),
        kind="RoundRect",r=3.1,holes=[((0,0,0),4.04)]),
    cyl("Motor_register_recess_envelope",11.15,gear_rear-.05,gear_rear+2.05,kind="CutCylinder"))
add_part("MGL17G5_Output",silver,7800,
    cyl("D8_output_21p5mm",4,face,tip),
    box("Shaft_keyway_envelope",(-1.01,3,tip-13.1),(1.01,4.25,tip-.3),kind="CutBox"))
place("MGL17G5Body","MGL17G5_Housing","GearStopLeft")
# The existing mate measures this name. Its reference is now the dimensioned MGL output shaft.
place("ReducerOutputGauge","MGL17G5_Output","SupportedInput")

motor_main=gear_rear-60.1
motor_brake=motor_main-20
add_part("Stepper17E1KBK05_07",gray,5100,
    box("NEMA17_front_to_motor_end",(-21.1,-21.1,motor_main),(21.1,21.1,gear_rear),
        kind="RoundRect",r=4,holes=[((0,0,0),2.55)]),
    cyl("D22_register_projection",11,gear_rear-.08,gear_rear+1.8),
    cyl("D5_motor_input_shaft_24mm",2.5,gear_rear+1.72,gear_rear+24),
    box("D_shaft_flat",(-2,1.9,gear_rear+9),(2,2.65,gear_rear+24.1),kind="CutBox"))
add_part("Brake24V_0p5Nm",brake,3400,
    box("Power_off_brake_envelope",(-21,-21,motor_brake),(21,21,motor_main),kind="RoundRect",r=4))
add_part("EncoderRearHousing",gray,2100,
    box("Rear_encoder_and_cable_exit",(-21,-21,motor_rear),(21,21,motor_brake),
        kind="RoundRect",r=4.5))
place("StepperBody","Stepper17E1KBK05_07","MGL17G5Body")
place("PowerOffBrake","Brake24V_0p5Nm","StepperBody")
place("MotorEncoderCover","EncoderRearHousing","PowerOffBrake")

# The harness is a placement allowance around the catalog pigtail, with a selected 25 mm planning bend.
bend_radius=25
bend_z=motor_rear
bend_center_y=-41
bend=[(0,bend_center_y+radius*math.cos(a),bend_z-radius*math.sin(a))
      for radius,angles in [(bend_radius+3.8,[i*math.pi/40 for i in range(21)]),
                            (bend_radius-3.8,[i*math.pi/40 for i in range(20,-1,-1)])] for a in angles]
add_part("HarnessBendReserve",[.20,.50,.47],1150,
    shape("Cable_pigtail_minimum_bend_R25","Profile",(0,0,0),(0,8),axis=0,contours=[bend]))
add_part("PigtailConnectorReserve",[.37,.52,.58],1600,
    box("DB15_mated_connector_and_grip_space",(-19,-69,motor_rear-32.5),(19,-41,motor_rear-17.5),
        kind="RoundRect",r=2.5))
place("HarnessBend","HarnessBendReserve","MotorEncoderCover")
place("PigtailPlug","PigtailConnectorReserve","HarnessBend")

rail_grip=abs(rail_end-front_carrier)+(rail_end-face)-3.15+3.95
add_part("RailTieM4",silver,7800,
         cyl("M4_through_bolt",1.94,-rail_grip,.09),cyl("Recessed_low_head",3.15,0,2.65))
add_part("GearClampTieM4",silver,7800,
         cyl("M4_cross_tie",1.94,-51.1,.09),cyl("Clamp_socket_head",3.1,0,2.90))
threads=[]
for k,(x,y) in enumerate(rail_bolts,1):
    name=f"RailTie_{k}"
    place(name,"RailTieM4","GearStopLeft",(x,axis_y+y,face+3.15),z_reverse)
    threads.append([name,"InputCarrier"])
for k,y in enumerate((-23.5,23.5),1):
    name=f"GearClampTie_{k}"
    place(name,"GearClampTieM4","GearJawRight",(26,axis_y+y,clamp_z),z_to_x)
    threads.append([name,"GearStopLeft"])

# Tool proxies are loaded as temporary solids, with their tips clear of the fastener heads.
add_part("ClampToolProbe",[.74,.60,.32],7800,cyl("D5_axial_tool_envelope",2.5,0,35))
add_part("CouplerToolProbe",[.74,.60,.32],7800,cyl("D4_axial_tool_envelope",2.0,0,25))


def sw_pose(position,rotation=eye):
    return list(rotation)+list(position)+[1.,0.,0.,0.]


probes=[]
for k,y in enumerate((-23.5,23.5),1):
    probes.append(dict(Name=f"Tool_Clamp{k}",File=files["ClampToolProbe"],
                       Transform=sw_pose(mm((29.12,axis_y+y,clamp_z)),z_to_x)))
probes.append(dict(Name="Tool_Coupler",File=files["CouplerToolProbe"],
                   Transform=sw_pose(mm((7.7,axis_y+8.55,-114.2)),z_to_y)))

whole=[]
for item in machine["Components"]:
    entry=copy.deepcopy(item)
    if entry["Name"]=="Detailed J2 shoulder":
        entry["File"]=rel(CAD/"J2_Packaged_Drive.SLDASM")
    else:
        old=(INTEGRATED/"CAD"/item["File"]).resolve()
        local=CAD/"arm-parts"/old.name
        if not local.exists():
            shutil.copy2(old,local)
        entry["File"]=rel(local)
    whole.append(entry)

specs=dict(Motor="17E1KBK05-07", MotorW_mm=42.2, MotorLength_mm=112.1, MotorMass_kg=.76,
    Gearhead="MGL17-G5", GearheadW_mm=42, GearheadLength_mm=55, OutputD_mm=8, OutputLength_mm=21.5,
    MotorInputD_mm=5, MotorInputLength_mm=24, BrakeV=24, BrakeStaticNm=.5, HarnessBendMm=bend_radius,
    GearFrontZ_mm=face, GearRearZ_mm=gear_rear, MotorRearZ_mm=motor_rear,
    GearFaceStrategy="Size-based case clamp with positive front abutment. Verify as-built housing flats and case clamping before release.",
    ConnectorStrategy="Planning envelope for the mated pigtail connectors. Verify cable exit and minimum bend against the chosen harness.",
    MotorSource="https://www.omc-stepperonline.com/p-series-nema-17-closed-loop-stepper-motor-72ncm-101-98oz-in-with-electromagnetic-brake-17e1kbk05-07",
    GearSource="https://www.omc-stepperonline.com/mgl-series-planetary-gearbox-gear-ratio-5-1-backlash-30arc-min-for-5mm-shaft-standard-nema-17-stepper-motor-mgl17-g5")
result=dict(Parts=new,Instances=all_items,Files=files,WholeArm=whole,Slide=slide,AddedFit=fits,
    SlotTravelMm=base["SlotTravelMm"],ToolProbes=probes,ThreadPairs=threads,RemovalStepsMm=[0,5,10,15,20,25,30,35],
    RemovedWithDrive=["MGL17G5Body","ReducerOutputGauge","StepperBody","PowerOffBrake",
                      "MotorEncoderCover","HarnessBend","PigtailPlug"],
    ServiceSkips=["GearJawRight","GearClampTie_1","GearClampTie_2"],
    Specs=specs)
(SOURCE/"drive_layout.json").write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
print(f"{len(all_items)} shoulder placements, {len(whole)} full-arm placements, {len(new)} generated parts")
