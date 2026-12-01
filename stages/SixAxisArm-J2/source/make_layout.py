"""Generate J2 dimensions in metres and a first-pass drivetrain calculation."""

import csv
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "source"
PITCH = 3
SMALL, LARGE, BELT_TEETH = 15, 60, 74
R, r = LARGE * PITCH / math.tau, SMALL * PITCH / math.tau
L = BELT_TEETH * PITCH
IDENTITY = [1,0,0,0,1,0,0,0,1]
Z_NEGATIVE = [1,0,0,0,-1,0,0,0,-1]
Y_POSITIVE = [1,0,0,0,0,-1,0,1,0]
ORANGE = [.91,.30,.065]
DARK = [.15,.20,.25]
STEEL = [.54,.59,.65]
ALUMINUM = [.67,.72,.76]
BLACK = [.10,.12,.15]
GREEN = [.10,.36,.25]


def mm(values):
    return [round(v/1000, 11) for v in values]


def center_distance():
    lo, hi = R-r, 100
    for _ in range(60):
        center = (hi+lo)/2
        half = math.asin((R-r)/center)
        length = 2*math.sqrt(center**2-(R-r)**2)+math.pi*(R+r)+2*(R-r)*half
        if length < L:
            lo = center
        else:
            hi = center
    return (hi+lo)/2


C = center_distance()
ANGLE = math.asin((R-r)/C)
parts = []
instances = []


def shape(name, kind, center, size, axis=2, radius=0, holes=(), contours=()):
    return dict(Name=name, Kind=kind, Center=mm(center), Size=mm(size),
                Axis=axis, Radius=radius/1000, Holes=[
                    dict(Center=mm(p), Radius=d/1000) for p,d in holes
                ], Contours=[[mm(p) for p in loop] for loop in contours])


def cyl(name, center, outer, depth, holes=()):
    return shape(name, "Cylinder", center, (outer,depth), holes=holes)


def annulus(name, center, outer, depth, bore, holes=()):
    return shape(name, "Tube", center, (outer,depth,bore), holes=holes)


def plate(name, center, size, radius, holes=(), axis=2):
    return shape(name, "RoundRect", center, size, axis, radius, holes)


def poly(name, center, depth, loops, axis=2, holes=()):
    return shape(name, "Profile", center, (0,depth), axis, holes=holes, contours=loops)


def arc_points(x, y, radius, start, end, count=10):
    return [(x+radius*math.cos(start+(end-start)*i/count),
             y+radius*math.sin(start+(end-start)*i/count),0)
            for i in range(count+1)]


def motor_plate_profile():
    corners = [(23.5,C+23.5),(-23.5,C+23.5),(-23.5,C-23.5),(23.5,C-23.5)]
    outer = []
    for quadrant,(x,y) in enumerate(corners):
        outer += arc_points(x,y,6,quadrant*math.pi/2,(quadrant+1)*math.pi/2)
    loops = [outer]
    for (x,y,_), radius in motor_plane_holes:
        upper=arc_points(x,y+1.6,radius,0,math.pi)
        lower=arc_points(x,y-1.6,radius,math.pi,2*math.pi)
        loops.append(upper+lower)
    return loops


def bolt_pattern(bolt_radius, count, hole_radius, phase=0):
    return [((bolt_radius*math.cos(phase+i*math.tau/count),
              bolt_radius*math.sin(phase+i*math.tau/count),0), hole_radius) for i in range(count)]


def part(name, color, density, *shapes):
    parts.append(dict(Name=name, Color=color, Density=density, Shapes=shapes))


def place(name, part_name, parent, position=(0,0,0), rotation=IDENTITY, role="FixedMount"):
    instances.append(dict(Name=name, Part=part_name, Parent=parent, Position=mm(position),
                          Rotation=rotation, Role=role))


cartridge_holes = bolt_pattern(29,4,2.25,math.pi/4)
output_holes = bolt_pattern(22,6,2.25)
motor_holes = [((x,y,0),1.70) for x in (-15.5,15.5) for y in (-15.5,15.5)]
motor_plane_holes = [((p[0],p[1]+C,0),h) for p,h in motor_holes]
standoff_holes = [((x,C+y,0),2.20) for x in (-25.5,25.5) for y in (-21,21)]
stay_holes = [((-35,-23,0),2.2),((35,-23,0),2.2)]
part("StationaryFrame", ORANGE, 2700,
     plate("Bearing_mount_and_standoff_holes",(0,19,-45),(84,112,4),8,
           [((0,0,0),17.2)]+[(p,1.65) for p,_ in cartridge_holes]+standoff_holes+stay_holes))
part("YawFoot", DARK, 2700,
     plate("Yaw_mounting_plate",(0,54,-25),(68,6,44),4.0,axis=1,
           holes=[((x,0,-25+z),2.75) for x in (-17,17) for z in (-14,14)]))
part("FrameGusset", ORANGE, 2700,
     poly("Triangulated_support",(0,0,0),6,
          [[(0,22,-43),(0,51,-43),(0,51,-14)]],axis=0))
part("Cartridge", ALUMINUM, 2700,
     annulus("Bearing_bore_32mm",(0,0,-24.55),24,36.9,16.0),
     annulus("Outer_ring_axial_shoulder",(0,0,-24.5),16.25,15,14.4),
     annulus("Mounting_flange",(0,0,-41.1),33,3.8,16.0,cartridge_holes))
part("Bearing6002Outer", STEEL, 7800,
     annulus("Bearing_OD32_W9",(0,0,0),16,9,12.35))
part("Bearing6002Inner", STEEL, 7800,
     annulus("Bearing_ID15_W9",(0,0,0),10.6,9,7.5))
part("BearingSeal", BLACK, 1200,
     annulus("Sealed_bearing_face",(0,0,0),12.4,.55,10.72))
part("RearOuterRetainer", DARK, 2700,
     annulus("Rear_outer_ring_retainer",(0,0,-42),15.97,2,11.2))
part("FrontOuterRetainer", DARK, 2700,
     annulus("Front_outer_ring_retainer",(0,0,-7.12),15.97,1.75,11.2))
part("RearInnerCollar", STEEL, 7800,
     annulus("Rear_inner_ring_clamping_collar",(0,0,-42),10.55,2,5.05))
part("FrontInnerSpacer", STEEL, 7800,
     annulus("Front_inner_ring_spacer",(0,0,-6.75),10.55,2.5,7.52))
part("OutputSpindle", STEEL, 7800,
     cyl("Rear_drive_journal_D10",(0,0,-55.425),5,29.15),
     cyl("Bearing_journal_D15",(0,0,-23),7.5,36),
     cyl("Output_face_6X_M4_tap_cores",(0,0,-2.75),27,5.5,[(p,1.65) for p,_ in output_holes]),
     cyl("Output_pilot_D24",(0,0,.90),12,2.2))
part("ArmAdapter", ORANGE, 2700,
     annulus("Pilot_and_6X_arm_flange",(0,0,5),27,10,12.12,output_holes),
     plate("Arm_mounting_tongue",(0,-49,5),(36,53,10),5,
           [((x,y,0),2.25) for x in (-10,10) for y in (-66,-44)]))

part("MotorPlate", DARK, 2700,
     poly("Motor_pilot_four_tension_slots",(0,C,-68),4,motor_plate_profile(),
          holes=[((0,C,0),11.8)]+standoff_holes))
part("DriveStandoff", ALUMINUM, 2700,
     annulus("19mm_tubular_standoff",(0,0,-56.5),4,19,2.15))
part("GearmotorEnvelope", DARK, 2600,
     annulus("5_to_1_gearhead_envelope",(0,0,-81.55),18.5,23.1,4.15),
     plate("42mm_servo_envelope",(0,0,-110.5),(42,42,36),4.4),
     plate("Mounting_nose",(0,0,-71.55),(43,43,3.1),4.5,
           [((0,0,0),4.15)]+motor_holes))
part("GearmotorSpindle", STEEL, 7800,
     cyl("Gearhead_output_D8",(0,0,-60.1),4,23.6),
     cyl("Axial_shoulder",(0,0,-69.15),6.4,1.7))


def teeth(radius, count):
    points=[]
    for index in range(count):
        for phase, rise in [(0,-1.05),(.17,-1.05),(.33,-.14),(.67,-.14),(.83,-1.05)]:
            angle = (index+phase)*math.tau/count
            points.append(((radius+rise)*math.cos(angle),(radius+rise)*math.sin(angle),0))
    return points


for label, radius, count, bore, hub in [
    ("Driven",R,LARGE,5.04,11.25),("Driver",r,SMALL,4.04,5.5)
]:
    part(label+"Pulley", ALUMINUM, 2700,
         poly(str(count)+"_tooth_visual_profile",(0,0,-55.5),9,[teeth(radius,count)],
              holes=[((0,0,0),bore)]),
         annulus("Back_flange",(0,0,-60.425),radius+.6,1.1,bore),
         annulus("Front_flange",(0,0,-50.575),radius+.6,1.1,bore),
         annulus("Clamping_hub",(0,0,-61.9),hub,4.1,bore))


def belt_loop(delta):
    points=[]
    for radius, center, start, end, n in [
        (R+delta,0,math.pi-ANGLE,2*math.pi+ANGLE,48),
        (r+delta,C,ANGLE,math.pi-ANGLE,30),
    ]:
        for index in range(n+1):
            t=start+(end-start)*index/n
            points.append((radius*math.cos(t),center+radius*math.sin(t),0))
    return points


part("TimingBelt", BLACK, 1200,
     poly("222mm_sync_belt_pitch_envelope",(0,0,-55.5),8.6,
          [belt_loop(1.28),belt_loop(-.12)]))
part("EncoderSupport", DARK, 2700,
     plate("Encoder_rear_bridge",(0,-4,-76.5),(80,46,3),5,
           [((x,-23,0),2.15) for x in (-35,35)]+[((x,y,0),1.5) for x in (-10,10) for y in (-10,10)]))
part("EncoderStay", ALUMINUM, 2700,
     annulus("28mm_bridge_standoff",(0,0,-61),3.8,28,2.15))
part("EncoderBoard", GREEN, 1850,
     plate("Output_angle_PCB",(0,0,-74.30),(26,24,1.4),2.0,
           [((x,y,0),1.50) for x in (-10,10) for y in (-10,10)]))
part("AngleIC", BLACK, 1800,
     plate("Angle_Sensor_IC",(0,0,-73.25),(6,6,.70),.35))
part("EncoderMagnet", STEEL, 7500,
     cyl("Diametric_magnet_envelope",(0,0,-70.75),3,1.5))
part("M4Bolt", STEEL, 7800,
     cyl("Simplified_M4_shank",(0,0,-4),1.95,8.2),
     shape("Hex_head","Hex",(0,0,1.4),(3.55,3.0)))
part("M4ArmBolt", STEEL, 7800,
     cyl("Simplified_M4x14_shank",(0,0,-6.9),1.95,14.0),
     shape("Hex_head","Hex",(0,0,1.4),(3.55,3.0)))
part("M3Bolt", STEEL, 7800,
     cyl("Simplified_M3_shank",(0,0,-2.8),1.45,5.8),
     shape("Hex_head","Hex",(0,0,1.05),(2.60,2.28)))

place("StationaryFrame","StationaryFrame","",role="Anchor")
place("YawFoot","YawFoot","StationaryFrame")
for side in (-1,1):
    place("Gusset_"+str(side),"FrameGusset","StationaryFrame",(29*side,0,0))
place("Cartridge","Cartridge","StationaryFrame")
place("RearBearingOuter","Bearing6002Outer","Cartridge",(0,0,-36.5))
place("FrontBearingOuter","Bearing6002Outer","Cartridge",(0,0,-12.5))
place("RearRetainer","RearOuterRetainer","Cartridge")
place("FrontRetainer","FrontOuterRetainer","Cartridge")
place("OutputSpindle","OutputSpindle","Cartridge",role="OutputPivot")
for k,z in [("Rear",-36.5),("Front",-12.5)]:
    place(k+"BearingInner","Bearing6002Inner","OutputSpindle",(0,0,z))
    for d in (-1,1):
        place(k+"Seal_"+str(d),"BearingSeal",k+"BearingOuter",(0,0,z+d*4.10))
place("InnerCollar","RearInnerCollar","OutputSpindle")
place("InnerSpacer","FrontInnerSpacer","OutputSpindle")
place("ArmAdapter","ArmAdapter","OutputSpindle")
place("DrivenPulley","DrivenPulley","OutputSpindle")
place("MotorPlate","MotorPlate","StationaryFrame")
place("GearmotorEnvelope","GearmotorEnvelope","MotorPlate",(0,C,0))
place("GearmotorSpindle","GearmotorSpindle","GearmotorEnvelope",(0,C,0),role="InputPivot")
place("DriverPulley","DriverPulley","GearmotorSpindle",(0,C,0))
place("TimingBelt","TimingBelt","StationaryFrame")
place("EncoderSupport","EncoderSupport","StationaryFrame")
for side in (-1,1):
    name="EncoderStay_"+str(side)
    place(name,"EncoderStay","StationaryFrame",(35*side,-23,0))
    place("EncoderBridgeBolt_"+str(side),"M4Bolt",name,(35*side,-23,-78),Z_NEGATIVE)
place("EncoderBoard","EncoderBoard","EncoderSupport")
place("AngleIC","AngleIC","EncoderBoard")
place("EncoderMagnet","EncoderMagnet","OutputSpindle")
for k,(p,_) in enumerate(cartridge_holes,1):
    place("CartridgeBolt_"+str(k),"M4Bolt","Cartridge",(p[0],p[1],-39.20))
for k,(p,_) in enumerate(output_holes,1):
    place("ArmBolt_"+str(k),"M4ArmBolt","ArmAdapter",(p[0],p[1],10))
for k,(p,_) in enumerate(standoff_holes,1):
    place("MotorStay_"+str(k),"DriveStandoff","StationaryFrame",p)
    place("MotorStayBolt_"+str(k),"M4Bolt","MotorPlate",(p[0],p[1],-70),Z_NEGATIVE)
for k,(p,_) in enumerate(motor_plane_holes,1):
    place("ServoBolt_"+str(k),"M3Bolt","GearmotorEnvelope",(p[0],p[1],-66))
for k,(x,y) in enumerate([(x,y) for x in (-10,10) for y in (-10,10)],1):
    place("EncoderScrew_"+str(k),"M3Bolt","EncoderBoard",(x,y,-73.6))


with (SOURCE/"pick_place_reference.csv").open(encoding="utf-8-sig",newline="") as f:
    trace = list(csv.DictReader(f))
time = [float(row["Time_s"]) for row in trace]
torque = [float(row["J2_Nm"]) for row in trace]
speed = [float(row["J2_deg_per_s"]) for row in trace]
peak = max(map(abs,torque))
rms = math.sqrt(sum((t1-t0)*(a*a+b*b)/2 for t0,t1,a,b in
                    zip(time,time[1:],torque,torque[1:]))/(time[-1]-time[0]))
design_torque = 2*peak
preload = 110
tension_difference = design_torque/(R/1000)
span, overhang = .024,.019
radial = 2*preload
moment = radial*overhang
gear_efficiency, belt_efficiency = .85,.95
nominal_total = 5*(LARGE/SMALL)
shaft_bend = 32*radial*.0145/(math.pi*.010**3)
shaft_twist = 16*design_torque/(math.pi*.010**3)
stats = dict(PulleyTeeth=[SMALL,LARGE], BeltPitchMm=PITCH, BeltTeeth=BELT_TEETH,
             PitchLengthMm=L, CenterDistanceMm=C,
             SmallWrapDeg=180-2*math.degrees(ANGLE),
             SmallTeethInMesh=SMALL*(.5-ANGLE/math.pi),
             MechanicalBeltRatio=LARGE/SMALL, AssumedGearheadRatio=5,
             TotalNominalRatio=nominal_total, J2SourceDurationS=time[-1]-time[0],
             MotorSlotTravelMm=3.2,
             J2PeakTorqueNm=peak, J2RMSTorqueNm=rms, J2PeakSpeedDegS=max(map(abs,speed)),
             CheckTorqueNm=design_torque, AssumedPreloadEachSpanN=preload,
             BeltTensionDifferenceN=tension_difference,
             IllustrativeSlackSpanN=preload-tension_difference/2,
             BearingSpanMm=span*1000, PulleyOverhangMm=overhang*1000,
             IllustrativeRearBearingReactionN=radial+moment/span,
             IllustrativeFrontBearingReactionN=moment/span,
             EstimatedMotorCheckTorqueNm=design_torque/(nominal_total*gear_efficiency*belt_efficiency),
             EstimatedMotorTraceRMSTorqueNm=rms/(nominal_total*gear_efficiency*belt_efficiency),
             EstimatedMotorMaxRpm=max(map(abs,speed))/6*nominal_total,
             NominalSpindleCombinedStressMPa=math.hypot(shaft_bend, math.sqrt(3)*shaft_twist)/1e6,
             EncoderAirGapMm=1.4)
assert abs(C - 50.064) < .002
assert preload > tension_difference/2

reference = json.loads((SOURCE/"arm-reference.json").read_text(encoding="utf-8-sig"))
j2 = next(joint for joint in reference["Joints"] if joint["Name"]=="J2_Shoulder")
origin = next(link["Origin"] for link in reference["Links"] if link["Name"]==j2["Child"])
assert j2["Axis"]==1 and origin==[0,.025,.125]
model=dict(Parts=parts, Instances=instances, Stats=stats,
           ShoulderWorldOriginM=origin, ShoulderWorldAxis=[0,1,0],
           ModuleToArmRotation=[[1,0,0],[0,0,1],[0,-1,0]],
           ExistingJointLimitsDeg=j2["LimitsDeg"])
(SOURCE/"j2-layout.json").write_text(json.dumps(model,indent=2),encoding="utf-8")
(ROOT/"output"/"preliminary_loads.json").write_text(json.dumps(stats,indent=2),encoding="utf-8")
print(f"{len(parts)} part designs, {len(instances)} components; belt centers {C:.3f} mm")
