"""Size the J2 load path from Simscape reactions and the native CAD dimensions."""

import json

import numpy as np

from merge_groups import ROOT, SOURCE, read_json


OUTPUT = ROOT / "output" / "j2-strength"
AXIS = np.array([0.0, 0.0, 1.0])
DESIGN_FACTOR = 2.0
PRELOADS = (90.0, 110.0, 130.0)
SKF_STATIC_N = 2850.0
STEEL_MIN_YIELD_MPA = 250.0
ALUMINUM_MIN_YIELD_MPA = 240.0


def norms(v):
    return np.linalg.norm(v, axis=-1)


def peak(v):
    return float(np.max(np.abs(v)))


def bolt_group(force, moment, centers, area_mm2, tensile_limit_mpa):
    """Elastic bolt distribution with no friction or pilot shear credit."""
    positions = centers - centers.mean(axis=0)
    x, y = positions.T
    tension = np.maximum(0.0, force[:, 2, None]/len(x)
                         + moment[:, 0, None]*y/np.sum(y*y)
                         - moment[:, 1, None]*x/np.sum(x*x))
    shear = force[:, None, :2]/len(x) + moment[:, 2, None, None] * np.column_stack((-y, x)) / np.sum(x*x+y*y)
    stress = np.sqrt(tension**2 + 3*norms(shear)**2)/area_mm2
    return dict(TensionPerBoltN=peak(tension), ShearPerBoltN=peak(norms(shear)),
                ExternalBoltStressMpa=peak(stress), ProofStressReferenceMpa=tensile_limit_mpa)


def shaft_section(force, belt_force, rear, front, belt_z, rear_z, front_z, cut_z, diameter, kb, kt):
    moment = np.cross((belt_z-cut_z)*AXIS, belt_force)
    for position, reaction in [(rear_z, rear), (front_z, front)]:
        if position < cut_z:
            moment += np.cross((position-cut_z)*AXIS, reaction)
    bend = norms(moment[:, :2])
    torque = np.abs(force[:, 5])
    axial = np.abs(force[:, 2])
    bending_mpa = kb * 32*bend/(np.pi*diameter**3)/1e6
    torsion_mpa = kt * 16*torque/(np.pi*diameter**3)/1e6
    von_mises = np.hypot(bending_mpa+4*axial/(np.pi*diameter**2)/1e6, np.sqrt(3)*torsion_mpa)
    return dict(DiameterMm=1000*diameter, CutModuleZMm=1000*cut_z,
                PeakBendingNm=peak(bend), PeakTorsionNm=peak(torque), PeakStressMpa=peak(von_mises),
                AssumedBendingKt=kb, AssumedTorsionKt=kt,
                ConditionalYieldMargin=STEEL_MIN_YIELD_MPA/peak(von_mises))


def reaction_case(force, moment, preload, geometry):
    rear_z, front_z, belt_z, drive_z, r, angle = geometry
    difference = -moment[:, 2]/r
    belt = np.column_stack((-np.sin(angle)*difference, np.full(len(force), 2*preload*np.cos(angle)),
                            np.zeros(len(force))))
    arm_radial = force.copy()
    arm_radial[:, 2] = 0
    about_rear = moment + np.cross(-rear_z*AXIS, arm_radial) + np.cross((belt_z-rear_z)*AXIS, belt)
    front = np.cross(AXIS, about_rear)/(front_z-rear_z)
    rear = -arm_radial-belt-front
    balance = moment[:, :2] + (np.cross(belt_z*AXIS, belt)
              + np.cross(rear_z*AXIS, rear) + np.cross(front_z*AXIS, front))[:, :2]
    if not np.allclose(balance, 0, atol=1e-10):
        raise RuntimeError("Bearing reaction moment balance failed.")
    thrust = np.abs(force[:, 2])
    equivalent = np.maximum.reduce([norms(rear[:, :2]), norms(front[:, :2]),
        .6*norms(rear[:, :2])+.5*thrust, .6*norms(front[:, :2])+.5*thrust])
    tight = preload + np.abs(difference)/2
    slack = preload - np.abs(difference)/2
    case = dict(PreloadPerSpanN=preload, PeakSpanDifferenceN=peak(difference),
        MinimumSlackSpanN=float(slack.min()), PeakTightSpanN=peak(tight),
        RearBearingRadialN=peak(norms(rear[:, :2])), FrontBearingRadialN=peak(norms(front[:, :2])),
        AxialN=peak(thrust), BearingStaticEquivalentN=peak(equivalent),
        BearingStaticCapacityRatio=SKF_STATIC_N/peak(equivalent), InputPulleyRadialN=peak(norms(belt)),
        GearheadNoseBendingNm=peak(norms(belt))*abs(belt_z-drive_z))
    return case, belt, rear, front


def design_drive(time, speed, torque, stats):
    ratio = stats["TotalNominalRatio"]
    belt_ratio = stats["MechanicalBeltRatio"]
    planetary_ratio = ratio/belt_ratio
    eta_planet, eta_belt = .85, .95
    output_friction = .20
    motor_side_inertia = 3.0e-5
    acceleration = np.gradient(speed, time)
    inertial = motor_side_inertia*ratio*np.abs(acceleration)
    steady = (np.abs(torque)+output_friction)/(ratio*eta_planet*eta_belt)
    operating = steady+inertial
    design = (DESIGN_FACTOR*np.abs(torque)+output_friction)/(ratio*eta_planet*eta_belt)+DESIGN_FACTOR*inertial
    return dict(Ratio=ratio, PlanetaryEfficiency=eta_planet, BeltEfficiency=eta_belt,
        AssumedOutputFrictionNm=output_friction, AssumedMotorAndGearheadInputInertiaKgM2=motor_side_inertia,
        MotorPeakRpm=peak(speed)*ratio*60/(2*np.pi), MotorPeakOperatingTorqueNm=peak(operating),
        MotorRMSOperatingTorqueNm=float(np.sqrt(np.trapezoid(operating**2,time)/(time[-1]-time[0]))),
        MotorDesignPeakTorqueNm=peak(design), MotorTraceHoldingDemandNm=peak(steady),
        GearheadDesignPeakOutputNm=(DESIGN_FACTOR*peak(torque)+output_friction)/(belt_ratio*eta_belt),
        GearheadRatio=planetary_ratio,
        MotorTorqueScreeningNm=dict(Continuous=.20, Peak=float(np.ceil(peak(design)*20)/20)),
        MotorBrakeStaticMinimumNm=DESIGN_FACTOR*peak(torque)/ratio)


def main():
    data = np.genfromtxt(OUTPUT/"j2_joint_wrenches.csv", delimiter=",", names=True)
    time = data["Time_s"]
    if len(time)!=891 or abs(time[-1]-8.9)>1e-8 or not np.all(np.isfinite(data.view(float))):
        raise ValueError("Expected the complete measured 8.9-second trajectory.")
    module = read_json(SOURCE/"j2-layout.json")
    installation = read_json(SOURCE/"integration-layout.json")
    parts = {p["Name"]:p["Shapes"] for p in module["Parts"]}
    instance = {x["Name"]:np.array(x["Position"]) for x in module["Instances"]}
    stats = module["Stats"]
    f1, m1, f2, m2 = (DESIGN_FACTOR*np.column_stack([data[f"J{j}_{f}{axis}_{unit}"]
        for axis in "xyz"]) for j,f,unit in [(1,"F","N"),(1,"M","Nm"),(2,"F","N"),(2,"M","Nm")])

    rear_z = instance["RearBearingInner"][2]
    front_z = instance["FrontBearingInner"][2]
    belt_z = np.array(parts["DrivenPulley"][0]["Center"])[2]
    head = parts["GearmotorEnvelope"][0]
    motor_face = head["Center"][2] + head["Size"][1]/2
    pitch = .003
    small_teeth,big_teeth = stats["PulleyTeeth"]
    radius = big_teeth*pitch/(2*np.pi)
    angle = np.arcsin((big_teeth-small_teeth)*pitch/(2*np.pi*instance["DriverPulley"][1]))
    geometry = rear_z, front_z, belt_z, motor_face, radius, angle
    cases = [reaction_case(f2,m2,preload,geometry) for preload in PRELOADS]
    nominal = cases[1][0]
    worst, belt, rear, front = cases[-1]
    if nominal["MinimumSlackSpanN"] <= 0:
        raise RuntimeError("The nominal belt case exceeds the assumed taut-belt model.")

    shafts = parts["OutputSpindle"]
    rear_step = shafts[1]["Center"][2]-shafts[1]["Size"][1]/2
    front_step = shafts[2]["Center"][2]-shafts[2]["Size"][1]/2
    loads = np.column_stack((f2,m2))
    shaft_checks = {
        "D10RearShoulder": shaft_section(loads,belt,rear,front,belt_z,rear_z,front_z,rear_step,
                                        2*shafts[0]["Size"][0],2.0,1.6),
        "D15FlangeShoulder": shaft_section(loads,belt,rear,front,belt_z,rear_z,front_z,front_step,
                                           2*shafts[1]["Size"][0],2.0,1.6)}

    flange = np.array([hole["Center"][:2] for hole in shafts[2]["Holes"]])
    flange_check = bolt_group(f2,m2,flange,8.78,580)
    mount_plane = np.array(parts["Cartridge"][2]["Center"])[2] - parts["Cartridge"][2]["Size"][1]/2
    cartridge_force = -rear-front+f2[:,2,None]*AXIS
    cartridge_moment = -np.cross((rear_z-mount_plane)*AXIS,rear)-np.cross((front_z-mount_plane)*AXIS,front)
    cartridge_centers = np.array([hole["Center"][:2] for hole in parts["Cartridge"][2]["Holes"]])
    cartridge_check = bolt_group(cartridge_force,cartridge_moment,cartridge_centers,8.78,580)

    web_centers = np.array([hole["Center"][:2] for hole in parts["ArmAdapter"][1]["Holes"]])
    c = np.cos(data["J2_angle_rad"])
    s = np.sin(data["J2_angle_rad"])
    def into_rotor(vector):
        x,y,z = vector.T
        return np.column_stack((c*x+s*y,-s*x+c*y,z))
    web_origin = np.r_[web_centers.mean(axis=0), .010]
    web_force = into_rotor(f2)
    web_moment = into_rotor(m2) - np.cross(web_origin,web_force)
    web_check = bolt_group(web_force,web_moment,web_centers,8.78,580)
    yaw_bolts = [item["Transform"][9:11] for item in installation["NewInstances"] if item["Name"]=="J1_M5x14MountBolt"]
    foot_plane_z = module["ShoulderWorldOriginM"][2] - (parts["YawFoot"][0]["Center"][1]
                                                        + parts["YawFoot"][0]["Size"][1]/2)
    foot_moment = m1 + np.cross((installation["YawOrigin"][2]-foot_plane_z)*AXIS,f1)
    foot_check = bolt_group(f1,foot_moment,np.array(yaw_bolts),14.2,580)

    # Screen the frame at the foot as an unbraced strip, assigning the full foot wrench to this section.
    top_of_foot = foot_plane_z + parts["YawFoot"][0]["Size"][1]
    plate_moment = m1 + np.cross((installation["YawOrigin"][2]-top_of_foot)*AXIS,f1)
    frame = parts["StationaryFrame"][0]
    width, _, thickness = frame["Size"]
    frame_axial = np.abs(f1[:,2])/(width*thickness)
    frame_bend = 6*np.abs(plate_moment[:,0])/(width*thickness**2) + 6*np.abs(plate_moment[:,1])/(thickness*width**2)
    frame_shear = 1.5*norms(f1[:,:2])/(width*thickness) + 3*np.abs(plate_moment[:,2])/(width*thickness**2)
    frame_stress = peak(np.hypot(frame_axial + frame_bend, np.sqrt(3)*frame_shear))/1e6
    frame_check = dict(WidthMm=1000*width, ThicknessMm=1000*thickness, PeakGrossStressMpa=frame_stress,
                       ConditionalYieldMargin=ALUMINUM_MIN_YIELD_MPA/frame_stress)

    drive = design_drive(time,data["J2_speed_rad_s"],data["J2_command_Nm"],stats)
    drive.update(MinimumRadialLoadAtPulleyN=worst["InputPulleyRadialN"],
                 PulleyOverhangFromGearheadMm=1000*abs(belt_z-motor_face),
                 MinimumBendingAtGearheadNm=worst["GearheadNoseBendingNm"])
    original_rear = min(shape["Center"][2] - shape["Size"][2 if shape["Kind"]=="RoundRect" else 1]/2
                        for shape in parts["GearmotorEnvelope"])
    drive["CatalogScreen"] = dict(
        MotorModel="STEPPERONLINE 17E1KBK05-07", MotorStaticHoldingNm=.72,
        MotorStaticBrakeNm=.50, BrakeVolts=24, MotorRotorInertiaKgM2=1.1e-5,
        GearheadModel="STEPPERONLINE MGL17-G5", GearheadInputInertiaKgM2=3e-6,
        GearheadQuotedRadialN=300, GearheadQuotedMaxTorqueNm=9, GearheadOutputShaftMm=8,
        CandidateMotorBodyMm=112.1, CandidateGearheadBodyMm=55,
        CurrentCadMotorAndGearheadDepthMm=1000*(motor_face-original_rear),
        ExtraRearDepthAtSameMountFaceMm=167.1-1000*(motor_face-original_rear),
        Status="Bench candidate only: check continuous/peak torque at low speed, radial rating at 14.5 mm, brake and packaging.",
        MotorSource="https://www.omc-stepperonline.com/download/17E1KBK05-07.pdf",
        GearheadSource="https://www.omc-stepperonline.com/mgl-series-planetary-gearbox-gear-ratio-5-1-backlash-30arc-min-for-5mm-shaft-standard-nema-17-stepper-motor-mgl17-g5")
    report = dict(Samples=len(time), DurationS=float(time[-1]), LoadMultiplier=DESIGN_FACTOR,
        MeasuredPeakJ2RadialN=peak(norms(f2[:,:2]))/DESIGN_FACTOR,
        MeasuredPeakJ2AxialN=peak(f2[:,2])/DESIGN_FACTOR,
        MeasuredPeakJ2CrossAxisMomentNm=peak(norms(m2[:,:2]))/DESIGN_FACTOR,
        MeasuredPeakJointTorqueNm=peak(m2[:,2])/DESIGN_FACTOR,
        BeltWrapDeg=float(180-2*np.rad2deg(angle)), BeltEngagedTeeth=float(small_teeth*(np.pi-2*angle)/(2*np.pi)),
        BeltSupportCases=[case[0] for case in cases], Shaft=shaft_checks, Frame=frame_check,
        Fasteners=dict(OutputFlangeM4=flange_check, CartridgeM4=cartridge_check,
                       UpperWebM4=web_check, YawFootM5=foot_check), Drive=drive,
        Assumptions=[
            "The measured joint wrench has the output moving group lumped at the J2 origin.",
            "External fastener loads exclude preload, thread stripping, joint contact compliance and welds.",
            "The shaft uses assumed notch stress factors; fatigue, fillets and hub torque transfer need verification.",
            "The gross frame section is screened as an unbraced plate; local bearing-seat fit and joints are excluded.",
            "The belt is ideal and holds its assumed mean span tension. The installed tension and tooth rating are unverified.",
            "SKF 6002 static rating is a comparison. Oscillatory bearing life and axial load sharing require a detailed model.",
            "The 2x wrench case is based on the 120 g pick cycle, including contact. Impacts and hard stops are outside this case."
        ])
    (OUTPUT/"j2_strength_and_drive.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(report,indent=2))


if __name__ == "__main__":
    main()
