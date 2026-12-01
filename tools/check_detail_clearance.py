"""Check detailed CAD geometry against the table throughout a simulated path."""

import csv
import json
from pathlib import Path

import numpy as np

from merge_detail_geometry import read_stl

DETAIL = Path(__file__).resolve().parents[1] / "detail"


def rotation(axis, angles):
    matrices = np.tile(np.eye(3), (len(angles), 1, 1))
    i, j = (axis+1)%3, (axis+2)%3
    matrices[:,i,i] = np.cos(angles)
    matrices[:,j,j] = np.cos(angles)
    matrices[:,i,j] = -np.sin(angles)
    matrices[:,j,i] = np.sin(angles)
    return matrices


def main():
    layout = json.loads((DETAIL / "detail-layout.json").read_text())
    with (DETAIL / "sim" / "pick_place_trace.csv").open(encoding="utf-8-sig",newline="") as stream:
        rows = list(csv.DictReader(stream))
    n = len(rows)
    angles = np.deg2rad([[float(row[f"J{i}_deg"]) for i in range(1,7)] for row in rows])
    origins = {part["Name"]: np.array(part["Origin"]) for part in layout["Links"]}
    poses = {"Base": (np.tile(np.eye(3), (n,1,1)), np.zeros((n,3)))}
    for index, joint in enumerate(layout["Joints"]):
        parent, child = joint["Parent"], joint["Child"]
        orient, position = poses[parent]
        offset = origins[child] - origins[parent]
        poses[child] = (orient @ rotation(joint["Axis"], angles[:,index]), position + orient @ offset)
    palm_rotation, palm_origin = poses["ToolCarrier"]
    for index, group in enumerate(("JawLeft","JawRight"),1):
        offset = np.tile(layout["Fingers"][index-1], (n,1))
        offset[:,1] -= np.sign(offset[0,1])*np.array([float(row[f"Jaw{index}Travel_m"]) for row in rows])
        position = palm_origin + np.einsum("nij,nj->ni", palm_rotation, offset)
        poses[group] = (palm_rotation, position)
    minima = {}
    for name, (orient, position) in poses.items():
        if name == "Base":
            continue
        points = np.unique(read_stl(DETAIL / "group_mesh" / (name+".stl")).reshape(-1,3), axis=0)
        minimum = np.inf
        for start in range(0,n,48):
            z = orient[start:start+48,2,:] @ points.T + position[start:start+48,2,None]
            minimum = min(minimum, float(z.min()))
        minima[name] = minimum
        print(f"{name}: minimum tabletop clearance {minimum*1000:.2f} mm")
    minimum = min(minima.values())
    print(f"Overall clearance across {n} recorded poses: {minimum*1000:.2f} mm")
    assert minimum > 0, "A moving CAD group reached or crossed the tabletop"


if __name__ == "__main__":
    main()
