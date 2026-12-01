"""Build pick-and-place rigid groups from the installed native parts."""

import json
import struct
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "source"
DETAIL = ROOT / "detail"
GEOMETRY = SOURCE / "geometry"
STL = np.dtype([("normal","<f4",(3,)),("points","<f4",(3,3)),("flag","<u2")])


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def read_mesh(path):
    content=path.read_bytes()
    count,=struct.unpack_from("<I",content,80)
    return np.frombuffer(content,dtype=STL,count=count,offset=84)["points"]


def write_mesh(path,triangles):
    data=np.zeros(len(triangles),dtype=STL)
    data["points"]=triangles
    vectors=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
    length=np.linalg.norm(vectors,axis=1,keepdims=True)
    np.divide(vectors,length,out=data["normal"],where=length>0)
    path.write_bytes(b"SolidWorks CAD tessellation in metres".ljust(80,b" ")+
                     struct.pack("<I",len(data))+data.tobytes())


def mass_component(entry,rotation,offset):
    matrix=entry.get("InertiaAboutCenterKgM2",entry.get("InertiaKgM2"))
    return (entry["MassKg"],rotation@np.array(entry["CenterM"])+offset,
            rotation@np.reshape(matrix,(3,3))@rotation.T)


def merge_mass(name,components,reflected=0.):
    mass=sum(x[0] for x in components)
    center=sum(m*c for m,c,_ in components)/mass
    tensor=np.zeros((3,3))
    for m,c,own in components:
        displacement=c-center
        tensor+=own+m*(np.dot(displacement,displacement)*np.eye(3)-np.outer(displacement,displacement))
    tensor[1,1]+=reflected
    assert np.linalg.eigvalsh(tensor).min()>0
    return dict(Name=name,MassKg=mass,CenterM=center.tolist(),InertiaKgM2=tensor.ravel().tolist())


def installed_module_meshes(module,origins):
    module_rotation=np.array(module["ModuleToArmRotation"])
    shoulder=origins["UpperArm"]
    categories={}
    for item in module["Instances"]:
        group={"OutputSpindle":"UpperArm","GearmotorSpindle":"Turret","TimingBelt":"Turret"}.get(
            item["Name"],categories.get(item["Parent"],"Turret"))
        categories[item["Name"]]=group
        part_rotation=np.reshape(item["Rotation"],(3,3)).T
        rotation=module_rotation@part_rotation
        offset=shoulder+module_rotation@np.array(item["Position"])-origins[group]
        triangles=read_mesh(GEOMETRY/"j2"/(item["Part"]+".stl"))@rotation.T+offset
        yield item["Name"],group,triangles


def integrate():
    placed=read_json(SOURCE/"integration-layout.json")
    module=read_json(SOURCE/"j2-layout.json")
    old=read_json(SOURCE/"legacy-rigid-groups.json")
    interface_parts={x["Name"]:x for x in read_json(GEOMETRY/"interface-mass.json")}
    properties=read_json(SOURCE/"J2_rigid_groups.json")["RigidGroups"]
    module_rotation=np.array(placed["ModuleToArmRotation"])
    j1,j2=(np.array(placed[key]) for key in ("YawOrigin","ShoulderOrigin"))
    origins={"Turret":j1,"UpperArm":j2}
    masses={group:[] for group in origins}
    meshes={group:[] for group in origins}
    module_meshes={"J2_Stationary":[],"J2_Output":[]}
    for _,group,triangles in installed_module_meshes(module,origins):
        meshes[group].append(triangles)
        module_meshes["J2_Stationary" if group=="Turret" else "J2_Output"].append(triangles)

    for name,group in [("Stationary","Turret"),("InputRotor","Turret"),("Belt","Turret"),("OutputRotor","UpperArm")]:
        masses[group].append(mass_component(properties[name],module_rotation,j2-origins[group]))

    for item in placed["NewInstances"]:
        group=item["Group"]
        name=item["Name"]
        sw=np.array(item["Transform"])
        rotation=sw[:9].reshape(3,3).T
        offset=sw[9:12]-origins[group]
        masses[group].append(mass_component(interface_parts[name],rotation,offset))
        meshes[group].append(read_mesh(GEOMETRY/(name+".stl"))@rotation.T+offset)

    ratio=module["Stats"]["MechanicalBeltRatio"]
    radius=.003*module["Stats"]["PulleyTeeth"][1]/(2*np.pi)
    reflected=ratio**2*properties["InputRotor"]["InertiaAboutSpindleAxisKgM2"]+properties["Belt"]["MassKg"]*radius**2
    replacements={name:merge_mass(name,masses[name],reflected if name=="UpperArm" else 0.)
                  for name in origins}
    for group,triangles in meshes.items():
        write_mesh(DETAIL/"group_mesh"/(group+".stl"),np.concatenate(triangles))
    for group,triangles in module_meshes.items():
        write_mesh(GEOMETRY/(group+".stl"),np.concatenate(triangles))
    result=[replacements.get(entry["Name"],entry) for entry in old]
    (DETAIL/"rigid-group-mass.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
    summary={
        "ReflectedBeltStageInertiaKgM2":reflected,
        "groups":[dict(Name=key,LegacyMassKg=next(p for p in old if p["Name"]==key)["MassKg"],
                       InstalledMassKg=replacements[key]["MassKg"]) for key in origins],
    }
    (ROOT/"output"/"integrated_mass_summary.json").write_text(json.dumps(summary,indent=2),encoding="utf-8")
    print(json.dumps(summary,indent=2))


if __name__=="__main__":
    integrate()
