"""Measure verified J1/J2 demands and conservative CAD clearance."""

import csv
import json
import sys

import numpy as np
from scipy.spatial import ConvexHull

from merge_groups import DETAIL, GEOMETRY, ROOT, SOURCE, installed_module_meshes, read_json, read_mesh


def positions(path):
    with path.open(encoding="utf-8-sig",newline="") as stream:
        return list(csv.DictReader(stream))


def values(rows,key):
    return np.array([float(row[key]) for row in rows])


def rotate(axis,angles):
    r=np.broadcast_to(np.eye(3),(len(angles),3,3)).copy()
    a,b=(axis+1)%3,(axis+2)%3
    r[:,a,a]=r[:,b,b]=np.cos(angles)
    r[:,b,a]=np.sin(angles)
    r[:,a,b]=-np.sin(angles)
    return r


def frames(layout,angles,jaw_travel):
    count=len(angles)
    origin={link["Name"]:np.array(link["Origin"]) for link in layout["Links"]}
    result={"Base":(np.broadcast_to(np.eye(3),(count,3,3)),np.zeros((count,3)))}
    for i,joint in enumerate(layout["Joints"]):
        parent,child=joint["Parent"],joint["Child"]
        orientation,position=result[parent]
        result[child]=(orientation@rotate(joint["Axis"],angles[:,i]),
                       position+orientation@(origin[child]-origin[parent]))
    orientation,position=result["ToolCarrier"]
    for i,name in enumerate(("JawLeft","JawRight")):
        offset=np.broadcast_to(layout["Fingers"][i],(count,3)).copy()
        offset[:,1]-=np.sign(offset[:,1])*jaw_travel[:,i]
        result[name]=(orientation,position+np.einsum("nij,nj->ni",orientation,offset))
    return result


def hull(triangles):
    points=np.unique(triangles.reshape(-1,3),axis=0)
    geometry=ConvexHull(points)
    return points[geometry.vertices],geometry.equations[:,:3]


def mesh_hull(path):
    return hull(read_mesh(path))


def ranges(transform,vertices):
    rotation,position=transform
    points=vertices@rotation.transpose(0,2,1)+position[:,None,:]
    return points.min(axis=1),points.max(axis=1)


def separating_gap(a,b,pose_a,pose_b,index):
    pa,na=a
    pb,nb=b
    ra,ta=pose_a[0][index],pose_a[1][index]
    rb,tb=pose_b[0][index],pose_b[1][index]
    delta=tb-ta
    axes=np.concatenate((na@ra.T,nb@rb.T,[delta/np.linalg.norm(delta)]))
    a_projection=(pa@ra.T+ta)@axes.T
    b_projection=(pb@rb.T+tb)@axes.T
    return max((b_projection.min(axis=0)-a_projection.max(axis=0)).max(),
               (a_projection.min(axis=0)-b_projection.max(axis=0)).max())


def clearance(pose,stator,stator_pieces,others):
    rotation,origin=pose["Turret"]
    inverse=rotation.transpose(0,2,1)
    mount=(np.broadcast_to(np.eye(3),rotation.shape),np.zeros_like(origin))
    lower,upper=stator[0].min(axis=0),stator[0].max(axis=0)
    part_lower=np.array([vertices.min(axis=0) for vertices,_ in stator_pieces])
    part_upper=np.array([vertices.max(axis=0) for vertices,_ in stator_pieces])
    result={}
    for name,(link,part) in others.items():
        link_rotation,link_origin=pose[link]
        local=(inverse@link_rotation,np.einsum("nij,nj->ni",inverse,link_origin-origin))
        minimum,maximum=ranges(local,part[0])
        gaps=np.maximum(minimum-upper,lower-maximum).max(axis=1)
        close=np.flatnonzero(gaps<.002)
        for index in close:
            distances=np.maximum(minimum[index]-part_upper,part_lower-maximum[index]).max(axis=1)
            for part_index in np.flatnonzero(distances<=0):
                distances[part_index]=separating_gap(stator_pieces[part_index],part,mount,local,index)
            gaps[index]=max(gaps[index],distances.min())
        result[name]=1000*float(gaps.min())
    return result


def read_points(path):
    return read_mesh(path).reshape(-1,3).astype(float)


def check_bore(points,center,axis,radius):
    axes=[i for i in range(3) if i!=axis]
    offset=points[:,axes]-center[axes]
    radial=np.linalg.norm(offset,axis=1)
    wall=points[np.abs(radial-radius)<2e-6,axis]
    if len(wall)==0 or np.ptp(wall)<.005:
        raise RuntimeError(f"No through bore at {center}, axis {axis}")


def interface_clearance(integration):
    module=read_json(SOURCE/"j2-layout.json")
    rotation=np.array(module["ModuleToArmRotation"])
    shoulder=np.array(module["ShoulderWorldOriginM"])
    yaw=np.array(integration["YawOrigin"])
    disk=read_points(GEOMETRY/"J1_J2RelievedMountDisk.stl")+yaw
    foot=read_points(GEOMETRY/"j2"/"YawFoot.stl")@rotation.T+shoulder
    adapter=read_points(GEOMETRY/"j2"/"ArmAdapter.stl")@rotation.T+shoulder
    arm=read_points(GEOMETRY/"UpperArm_J2Interface.stl")+shoulder
    arm=arm[arm[:,2]<shoulder[2]+.10]
    gap_base=foot[:,2].min()-disk[:,2].max()
    gap_web=arm[:,1].min()-adapter[:,1].max()
    bolts={}
    stats={}
    for name in ("J1_M5x14MountBolt","J2_M4WebBolt"):
        points=read_points(GEOMETRY/(name+".stl"))
        poses=[np.array(item["Transform"]) for item in integration["NewInstances"] if item["Name"]==name]
        assert len(poses)==4
        engagements=[]
        seating=[]
        for index,pose in enumerate(poses,1):
            center=pose[9:12]
            placed=points@pose[:9].reshape(3,3)+center
            if name=="J1_M5x14MountBolt":
                check_bore(foot,center,2,.00275)
                check_bore(disk,center,2,.00210)
                seating.append(center[2]-foot[:,2].max())
                engagements.append(disk[:,2].max()-placed[:,2].min())
            else:
                check_bore(adapter,center,1,.00225)
                check_bore(arm,center,1,.00165)
                seating.append(center[1]-adapter[:,1].min())
                engagements.append(placed[:,1].max()-arm[:,1].min())
                bolts[f"M4WebBolt{index}"]=("UpperArm",hull(placed-shoulder))
        if min(engagements)<.007 or max(abs(np.array(seating)))>2e-6:
            raise RuntimeError(f"Insufficient engagement or incorrect seat for {name}")
        stats[name]=dict(Count=len(poses),MinimumAxialEngagementMm=1000*min(engagements))
    if max(abs(gap_base),abs(gap_web))>2e-6:
        raise RuntimeError("A mounting face does not seat")
    bolts["J2ArmAdapter"]=("UpperArm",hull(adapter-shoulder))
    return bolts,dict(YawInterfaceSeatingGapMm=1000*gap_base,
                      ShoulderWebSeatingGapMm=1000*gap_web,Fasteners=stats)


def statistics(rows,axis):
    time=values(rows,"Time_s")
    torque=values(rows,f"J{axis}_Nm")
    speed=values(rows,f"J{axis}_deg_per_s")
    return dict(PeakTorqueNm=float(np.abs(torque).max()),
                RMSTorqueNm=float(np.sqrt(np.trapezoid(torque**2,time)/(time[-1]-time[0]))),
                PeakSpeedDegS=float(np.abs(speed).max()))


def main():
    geometry=DETAIL/"group_mesh"
    layout=read_json(ROOT/"arm-layout.json")
    installed=read_json(SOURCE/"integration-layout.json")
    stator=mesh_hull(GEOMETRY/"J2_Stationary.stl")
    origins={"Turret":np.array(installed["YawOrigin"]),"UpperArm":np.array(installed["ShoulderOrigin"])}
    module=read_json(SOURCE/"j2-layout.json")
    stator_pieces=[hull(triangles) for _,group,triangles in installed_module_meshes(module,origins)
                   if group=="Turret"]
    others={name:(name,mesh_hull(geometry/(name+".stl"))) for name in
            ("Forearm","WristRoll","WristPitch","ToolCarrier","JawLeft","JawRight")}
    others["UpperArm"]=("UpperArm",mesh_hull(GEOMETRY/"UpperArm_J2Interface.stl"))
    bolts,interfaces=interface_clearance(installed)
    others.update(bolts)
    sweep=np.zeros((171,6))
    sweep[:,1]=np.deg2rad(np.arange(-75,96))
    independent=clearance(frames(layout,sweep,np.zeros((len(sweep),2))),stator,stator_pieces,others)
    print("Independent J2 sweep stator-to-arm separation (mm):", min(independent.values()))
    if min(independent.values())<=0:
        raise RuntimeError("Stator clearance unresolved in the J2-only sweep: "+str(independent))
    if "--precheck" in sys.argv:
        return

    after=positions(DETAIL/"sim"/"pick_place_trace.csv")
    before=positions(SOURCE/"legacy-pick-place.csv")
    angles=np.column_stack([np.deg2rad(values(after,f"J{i}_deg")) for i in range(1,7)])
    jaws=np.column_stack([values(after,f"Jaw{i}Travel_m") for i in (1,2)])
    pose=frames(layout,angles,jaws)
    operating=clearance(pose,stator,stator_pieces,others)
    table_minima=[ranges(pose[link],part[0])[0][:,2].min() for link,part in others.values()]
    table_minima.append(ranges(pose["Turret"],mesh_hull(geometry/"Turret.stl")[0])[0][:,2].min())
    table_minima.append(ranges(pose["UpperArm"],mesh_hull(GEOMETRY/"J2_Output.stl")[0])[0][:,2].min())
    table_gap=1000*float(min(table_minima))
    if min(operating.values())<=0 or table_gap<=0:
        raise RuntimeError("Motion clearance unresolved: "+str(operating)+" table "+str(table_gap))
    report=dict(
        SampleCount=len(after),DurationS=float(after[-1]["Time_s"]),
        JointLoads={f"J{i}":dict(Baseline=statistics(before,i),Integrated=statistics(after,i)) for i in (1,2,3)},
        J2Sweep=dict(MinDeg=-75,MaxDeg=95,StepDeg=1,StatorClearanceLowerBoundMm=independent),
        PickPlaceStatorClearanceLowerBoundMm=operating,MovingPartTableClearanceMm=table_gap,
        Interfaces=interfaces)
    (ROOT/"output"/"integrated_verification.json").write_text(json.dumps(report,indent=2),encoding="utf-8")
    print(json.dumps(report,indent=2))


if __name__=="__main__":
    main()
