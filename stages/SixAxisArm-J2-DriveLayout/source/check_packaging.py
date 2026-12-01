"""Check CAD-based J2 packaging, workcell reach, and HTD torque capacity."""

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
SOURCE = ROOT/"source"
OUT = ROOT/"output"
INT = ROOT.parent/"SixAxisArm-Integrated"
sys.path.insert(0,str(INT/"source"))
from check_integration import frames, positions, values
from merge_groups import read_json, read_mesh


def unique_hull(triangles):
    vertices=np.unique(triangles.reshape(-1,3),axis=0)
    return vertices[ConvexHull(vertices).vertices]


def drive_points(layout):
    pack=[]
    removed=[]
    for item in layout["Instances"]:
        if item["Name"] not in layout["AddedFit"]:
            continue
        mesh=read_mesh(SOURCE/"geometry"/(item["Part"]+".stl"))
        rotation=np.array(item["Rotation"]).reshape(3,3)
        vertices=unique_hull(mesh) @ rotation + np.array(item["Position"])
        pack.append(vertices)
        if item["Name"] in layout["RemovedWithDrive"]:
            removed.append(vertices)
    return np.concatenate(pack),np.concatenate(removed)


def in_module(poses, link_name, vertices, module_rotation, shoulder_offset):
    yaw, yaw_origin=poses["Turret"]
    link, location=poses[link_name]
    shoulder=yaw_origin+np.einsum("nij,j->ni",yaw,shoulder_offset)
    inverse=(yaw@module_rotation).transpose(0,2,1)
    local_rotation=inverse@link
    local_origin=np.einsum("nij,nj->ni",inverse,location-shoulder)
    return vertices@local_rotation.transpose(0,2,1)+local_origin[:,None,:]


def checked_clearance(module, arm_layout, drive, angles, jaws, travel):
    pose=frames(arm_layout,angles,jaws)
    module_rotation=np.array(module["ModuleToArmRotation"])
    shoulder_offset=np.array(module["ShoulderOrigin"])-np.array(module["YawOrigin"])
    groups=INT/"detail"/"group_mesh"
    files={name:groups/(name+".stl") for name in
           ("Forearm","WristRoll","WristPitch","ToolCarrier","JawLeft","JawRight")}
    files["UpperArm"]=INT/"source"/"geometry"/"UpperArm_J2Interface.stl"
    mounted=INT/"source"/"geometry"/"j2"/"ArmAdapter.stl"
    landmarks={link:unique_hull(read_mesh(path)) for link,path in files.items()}
    # The legacy adapter is local to the J2 module, while the upper-arm CAD link uses arm axes.
    adapter=unique_hull(read_mesh(mounted)) @ module_rotation.T
    drives_min,drives_max=drive.min(axis=0),drive.max(axis=0)
    drives_min[1]-=travel
    drives_max[1]+=travel
    results={}
    for link,vertices in list(landmarks.items())+[("J2Adapter",adapter)]:
        local=in_module(pose,"UpperArm" if link=="J2Adapter" else link,
                        vertices,module_rotation,shoulder_offset)
        lower,upper=local.min(axis=1),local.max(axis=1)
        gaps=np.maximum(lower-drives_max,drives_min-upper).max(axis=1)
        if np.min(gaps)<=0:
            raise RuntimeError(f"The new-drive envelope is not separable from {link} at all sampled poses.")
        results[link]=float(np.min(gaps)*1000)
    return results


def belt_rating():
    # Gates Light Power and Precision Drive Design Manual, printed page 42.
    lb_in_to_nm=.112984829
    baseline_6mm=(4.8+5.6)/2*lb_in_to_nm
    length_factor=.90
    gap=(60-15)*3/math.tau
    center=50.06446542
    travel=1.6
    wraps=[180-2*math.degrees(math.asin(gap/(center+delta))) for delta in (-travel,0,travel)]
    teeth=[15*angle/360 for angle in wraps]
    teeth_factor=.8
    prior=read_json(INT/"output"/"j2-strength"/"j2_strength_and_drive.json")["Drive"]
    required=prior["GearheadDesignPeakOutputNm"]
    nine=baseline_6mm*1.64*length_factor*teeth_factor
    candidate_gap=(64-16)*3/math.tau
    lo,hi=center-travel,center+travel
    for _ in range(55):
        mid=(lo+hi)/2
        length=2*math.sqrt(mid**2-candidate_gap**2) + (64+16)*3/2 +            + 2*candidate_gap*math.asin(candidate_gap/mid)
        if length>231:
            hi=mid
        else:
            lo=mid
    candidate_center=(lo+hi)/2
    candidate_wrap=180-2*math.degrees(math.asin(candidate_gap/candidate_center))
    # The 16T row at 20 rpm gives 17.0 lb-in for a 6 mm GT3 belt before corrections.
    candidate_before_length=17.0*lb_in_to_nm*1.64*teeth_factor
    candidate=dict(Part="Gates 231-3MGT3-9 / 9400-53302", DriverTeeth=16,DrivenTeeth=64,
                   CenterMm=candidate_center,ShiftFromCurrentMm=candidate_center-center,
                   SmallPulleyWrapDeg=candidate_wrap,FullTeeth=math.floor(16*candidate_wrap/360),
                   RatedAt20RpmBeforeLengthFactorNm=candidate_before_length,
                   MinimumLengthFactorToMeetLoad=required/candidate_before_length,
                   Scope="Engineering candidate. Requires matching GT sprockets and a fresh clearance and tooth-load check.",
                   Catalog="https://www.gates.com/content/dam/gates/home/knowledge-center/resource-library/catalogs/industrial-power-transmission-catalogue-en.pdf")
    return dict(DriveTeeth=15,DrivenTeeth=60,BeltPitchMm=3,BeltLengthMm=222,
                RatedPulleySpeedRangeRpm=[10,20],SimulatedPulleyPeakRpm=prior["MotorPeakRpm"]/5,
                NominalWrapDeg=wraps[1],WrapAcrossSlotDeg=wraps,
                TheoreticalMeshedTeeth=teeth,FullTeeth=math.floor(min(teeth)),
                Tabulated6mmBracketLbInAt14And16Teeth=[4.8,5.6],Interpolated15TBaseTorqueNm=baseline_6mm,
                LengthFactor=length_factor,WidthFactor9mm=1.64,FiveToothFactor=teeth_factor,
                CorrectedRatedTorque9mmNm=nine,RequiredPreExistingDesignTorqueNm=required,
                AvailableToRequiredRatio=nine/required,Passes=nine>=required,
                MaxIfUsing16TTableFor15T_9mmNm=5.6*lb_in_to_nm*1.64*length_factor*teeth_factor,
                Screened15mmAtFiveTeethNm=baseline_6mm*3.03*length_factor*teeth_factor,
                Screened15mmAtSixTeethNm=baseline_6mm*3.03*length_factor,
                WrapForSixTeethDeg=144.,AdditionalWrapRequiredAcrossSlotDeg=144-min(wraps),
                HigherTorqueCandidate=candidate,
                RatingScope="Gates HTD 3M catalog screen at 10–20 rpm, 15T interpolated between 14 and 16. "
                            "Below 10 rpm, reversals, starts, actual tooth form and belt tension require supplier review.",
                Source="https://www.gates.com/content/dam/documents-library/catalogs/light-power-and-precision-manual.pdf#page=43")


def layout_plot(table, yaw, motor_world, service_world):
    font_name="DejaVu Sans"
    for fp in (Path("C:/Windows/Fonts/msyh.ttc"), Path("/System/Library/Fonts/PingFang.ttc"), Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")):
        if fp.exists():
            fontManager.addfont(str(fp))
            font_name=FontProperties(fname=str(fp)).get_name()
            break
    plt.rcParams.update({"font.family":font_name,"axes.unicode_minus":False})
    fig,ax=plt.subplots(figsize=(8.9,6),layout="constrained")
    ax.add_patch(Rectangle((table[0],table[2]),table[1]-table[0],table[3]-table[2],
                           facecolor="#edf3f6",edgecolor="#627583",label="仿真桌面"))
    ax.add_patch(Circle(yaw[:2],np.linalg.norm(motor_world[:,:2]-yaw[:2],axis=1).max(),
                        fill=False,ls="--",lw=1.15,color="#a9a1a0",label="绕 J1 的驱动包络外接圆"))
    for points,color,style,label in [(motor_world,"#235b81","-","驱动与接头零位包络"),
                                     (service_world,"#cc762c","--","后撤 35 mm 的拆装位置")]:
        xy=points[:,:2]
        indices=ConvexHull(xy).vertices
        hull=xy[np.r_[indices,indices[0]]]
        ax.plot(hull[:,0],hull[:,1],style,lw=2,color=color,label=label)
    ax.scatter(*yaw[:2],c="#26394c",s=25,zorder=7)
    ax.annotate("J1 轴",yaw[:2],xytext=(.042,.02),color="#26394c",fontsize=10)
    ax.set(xlabel="世界 X（m）",ylabel="世界 Y（m）",title="J2 尾部驱动及拆装占用的工作台空间",aspect="equal")
    ax.legend(loc="upper right",frameon=True,fontsize=9)
    ax.grid(alpha=.25,linestyle=":")
    fig.savefig(OUT/"drive-workcell-envelope.png",dpi=161)
    plt.close(fig)


def main():
    layout=read_json(SOURCE/"drive_layout.json")
    arm=read_json(INT/"arm-layout.json")
    module=read_json(INT/"source"/"integration-layout.json")
    points,removable=drive_points(layout)
    lo,hi = arm["Joints"][1]["LimitsDeg"]
    solo=np.zeros((hi-lo+1,6))
    solo[:,1]=np.deg2rad(np.arange(lo,hi+1))
    travel=layout["SlotTravelMm"]/1000
    solo_clearance=checked_clearance(module,arm,points,solo,np.zeros((len(solo),2)),travel)
    trace=positions(INT/"detail"/"sim"/"pick_place_trace.csv")
    motion=np.deg2rad(np.column_stack([values(trace,f"J{i}_deg") for i in range(1,7)]))
    jaws=np.column_stack([values(trace,f"Jaw{i}Travel_m") for i in (1,2)])
    trace_clearance=checked_clearance(module,arm,points,motion,jaws,travel)
    rotation=np.array(module["ModuleToArmRotation"])
    shoulder=np.array(module["ShoulderOrigin"])
    yaw=np.array(module["YawOrigin"])
    system=points@rotation.T+shoulder
    service=(removable-np.array([0,0,.035]))@rotation.T+shoulder
    table=[-.15,.55,-.17,.41]
    ymin=float(system[:,1].min())
    min_z=float(system[:,2].min()-travel)
    if min_z<=0:
        raise RuntimeError("The packaged drive overlaps the work surface.")
    radius=float(np.linalg.norm(system[:,:2]-yaw[:2],axis=1).max())
    belt=belt_rating()
    report=dict(ShoulderSweepDeg=[lo,hi],ShoulderSweepSamples=len(solo),
                PickPlaceTrajectorySamples=len(trace),MinimumSweepSeparatingGapMm=min(solo_clearance.values()),
                MinimumTraceSeparatingGapMm=min(trace_clearance.values()),
                SoloClearanceByGroupMm=solo_clearance,ReplayClearanceByGroupMm=trace_clearance,
                MinDriveHeightAboveTableAcrossSlotMm=1000*min_z,ZeroYawDriveRearOverhangMm=1000*max(0,table[2]-ymin),
                ZeroYawRetreatRearOverhangMm=1000*max(0,table[2]-float(service[:,1].min())),
                PlanarKeepOutRadiusFromJ1Mm=1000*radius,
                CheckScope="AABB separating gaps in the J2 module frame, using actual CAD tessellation. "
                           "Full J2 travel with the other joints at neutral and the legacy six-axis pick-place poses. "
                           "Fit samples do not update the dynamics or certify arbitrary six-axis pose combinations.",
                Belt=belt,VendorDimensions=layout["Specs"])
    (OUT/"drive_packaging_and_belt.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf-8")
    layout_plot(table,yaw,system,service)
    print(f"Minimum J2 sweep separating gap {min(solo_clearance.values()):.2f} mm; "
          f"belt rated {belt['CorrectedRatedTorque9mmNm']:.3f} vs {belt['RequiredPreExistingDesignTorqueNm']:.3f} N m.")


if __name__=="__main__":
    main()
