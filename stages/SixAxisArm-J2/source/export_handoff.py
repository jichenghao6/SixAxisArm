"""Combine SolidWorks part mass properties at the J2 module coordinate origin."""

import csv
import json
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "output"


def outer(a, b):
    return [[x*y for y in b] for x in a]


def dot(a,b):
    return sum(x*y for x,y in zip(a,b))


def components(item, data):
    # SolidWorks stores the basis as three row vectors.
    a = item["Rotation"]
    axes = [[a[3*c+r] for c in range(3)] for r in range(3)]
    center = [dot(axis,data["CenterM"])+offset
              for axis,offset in zip(axes,item["Position"])]
    s = data["InertiaKgM2"]
    local = [s[3*i:3*i+3] for i in range(3)]
    tensor = [[sum(axes[i][k]*local[k][l]*axes[j][l]
                   for k in range(3) for l in range(3)) for j in range(3)] for i in range(3)]
    return data["MassKg"], center, tensor


def combine(group):
    m = sum(item[0] for item in group)
    center = [sum(mass * com[i] for mass,com,_ in group)/m for i in range(3)]
    inertia = [[0.0]*3 for _ in range(3)]
    for mass,coords,tensor in group:
        delta = [a-b for a,b in zip(coords,center)]
        distance_squared = dot(delta,delta)
        offsets = outer(delta,delta)
        for i in range(3):
            for j in range(3):
                inertia[i][j] += tensor[i][j] + mass*((distance_squared if i==j else 0)-offsets[i][j])
    # Both spindle axes run through local x = 0. Input and output use local Z.
    return dict(MassKg=m, CenterM=center, InertiaAboutCenterKgM2=inertia)


def main():
    layout = json.loads((ROOT/"source"/"j2-layout.json").read_text(encoding="utf-8"))
    mass = {item["Name"]:item for item in json.loads(
        (OUT/"CAD_mass_properties.json").read_text(encoding="utf-8-sig"))}
    models = layout["Instances"]
    assert set(mass) == {part["Name"] for part in layout["Parts"]}
    counts=Counter(item["Part"] for item in models)
    with (OUT/"J2_BOM.csv").open("w",encoding="utf-8-sig",newline="") as file:
        writer=csv.writer(file)
        writer.writerow(["Part","Quantity","MassPerPart_kg","MassTotal_kg"])
        for name,qty in counts.items():
            unit=mass[name]["MassKg"]
            writer.writerow([name,qty,round(unit,7),round(qty*unit,7)])

    named = {}
    groups = {}
    for part in models:
        fallback = named.get(part["Parent"],"Stationary")
        category = {"OutputSpindle":"OutputRotor","GearmotorSpindle":"InputRotor",
                    "TimingBelt":"Belt"}.get(part["Name"],fallback)
        named[part["Name"]]=category
        groups.setdefault(category,[]).append(components(part,mass[part["Part"]]))
    handoff = {name:combine(group) for name,group in groups.items()}
    for name, part_name in [("InputRotor","GearmotorSpindle"),("OutputRotor","OutputSpindle")]:
        axis_point = next(p["Position"] for p in models if p["Name"]==part_name)
        rotor = handoff[name]
        dx,dy=(rotor["CenterM"][i]-axis_point[i] for i in (0,1))
        rotor["InertiaAboutSpindleAxisKgM2"] = (
            rotor["InertiaAboutCenterKgM2"][2][2]+rotor["MassKg"]*(dx*dx+dy*dy))
        rotor["SpindleAxisPointM"] = axis_point
    document = dict(Frame="J2 module; dimensions in SI", RigidGroups=handoff)
    (OUT/"J2_rigid_groups.json").write_text(json.dumps(document,indent=2),encoding="utf-8")
    for name, item in handoff.items():
        print(f"{name}: {item['MassKg']:.4f} kg")


if __name__=="__main__":
    main()
