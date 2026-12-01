"""Build rigid-group mass properties and Simscape meshes from native CAD."""

import json
import struct
from pathlib import Path

import numpy as np

DETAIL = Path(__file__).resolve().parents[1] / "detail"
STL = np.dtype([("normal", "<f4", (3,)), ("points", "<f4", (3, 3)), ("attr", "<u2")])


def read_stl(path):
    with path.open("rb") as stream:
        stream.read(80)
        count, = struct.unpack("<I", stream.read(4))
        triangles = np.frombuffer(stream.read(), dtype=STL, count=count)["points"].copy()
        assert len(triangles) > 0 and np.isfinite(triangles).all(), str(path)
        return triangles


def write_stl(path, triangles):
    records = np.zeros(len(triangles), dtype=STL)
    records["points"] = triangles
    normals = np.cross(triangles[:,1]-triangles[:,0], triangles[:,2]-triangles[:,0])
    size = np.linalg.norm(normals, axis=1, keepdims=True)
    np.divide(normals, size, out=records["normal"], where=size > 0)
    with path.open("wb") as stream:
        stream.write(b"Detailed SolidWorks rigid group, metres".ljust(80, b" "))
        stream.write(struct.pack("<I", len(records)))
        stream.write(records.tobytes())


def pose(item):
    transform = item["Transform"]
    return np.array(transform[:9]).reshape(3, 3).T, np.array(transform[9:12])


def main():
    instances = json.loads((DETAIL / "instances.json").read_text())
    parts = {v["Name"]:v for v in json.loads((DETAIL / "part-mass.json").read_text())}
    geometry = {name:read_stl(DETAIL / "meshes" / (name + ".stl")) for name in parts}
    assert abs(np.ptp(geometry["Base"][:,:,0]) - .164) < .0003, "Unexpected CAD mesh length unit"
    by_name = {item["Name"]:item for item in instances}
    groups = dict.fromkeys(item["Group"] for item in instances)
    destination = DETAIL / "group_mesh"
    destination.mkdir(exist_ok=True)
    data = []
    for name in groups:
        group_to_world, group_origin = pose(by_name[name])
        triangles = []
        inertial_parts = []
        for item in (v for v in instances if v["Group"] == name):
            part = parts[item["Part"]]
            part_to_world, part_origin = pose(item)
            rotation = group_to_world.T @ part_to_world
            offset = group_to_world.T @ (part_origin-group_origin)
            center = rotation @ np.array(part["CenterM"]) + offset
            inertia = rotation @ np.array(part["InertiaKgM2"]).reshape(3,3) @ rotation.T
            inertial_parts.append((part["MassKg"], center, inertia))
            triangles.append(geometry[item["Part"]] @ rotation.T + offset)
        mass = sum(item[0] for item in inertial_parts)
        center = sum(item[0]*item[1] for item in inertial_parts) / mass
        moments = np.zeros((3,3))
        for child_mass, child_center, child_tensor in inertial_parts:
            delta = child_center-center
            moments += child_tensor + child_mass * (np.dot(delta,delta)*np.eye(3)-np.outer(delta,delta))
        assert np.linalg.eigvalsh(moments).min() > 0, name
        mesh = np.concatenate(triangles)
        write_stl(destination / (name + ".stl"), mesh)
        data.append(dict(Name=name, MassKg=mass, CenterM=center.tolist(),
                         InertiaKgM2=moments.ravel().tolist()))
        print(f"{name}: {mass:.4f} kg, {len(mesh)} triangles")
    (DETAIL / "rigid-group-mass.json").write_text(json.dumps(data, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
