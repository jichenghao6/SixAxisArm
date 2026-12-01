"""Render the SolidWorks tessellations in the measured pick-and-place pose."""

import argparse
import csv
import json
from pathlib import Path

import bpy
import bmesh
import numpy as np
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parents[1]
DETAIL = ROOT / "detail"
RENDERS = DETAIL / "render"
RENDERS.mkdir(exist_ok=True)
LAYOUT = json.loads((DETAIL / "detail-layout.json").read_text())
INSTANCES = json.loads((DETAIL / "instances.json").read_text())
PARTS = {part["Name"]: part for part in LAYOUT["Links"] + LAYOUT["HardwareParts"]}
BY_NAME = {item["Name"]: item for item in INSTANCES}
STL_RECORD = np.dtype([("normal", "<f4", (3,)), ("points", "<f4", (3, 3)), ("attr", "<u2")])


def cad_transform(item):
    pose = item["Transform"]
    result = Matrix(np.array(pose[:9]).reshape(3, 3).T).to_4x4()
    result.translation = Vector(pose[9:12])
    return result


def sample_pose():
    trace = DETAIL / "sim" / "pick_place_trace.csv"
    if not trace.exists():
        trace = ROOT / "sim" / "pick_place_trace.csv"
    with trace.open(encoding="utf-8-sig", newline="") as file:
        samples = csv.DictReader(file)
        return min(samples, key=lambda row: abs(float(row["Time_s"])-4.63))


def group_transforms(row):
    home = {name:cad_transform(item) for name,item in BY_NAME.items()}
    pose = {"Base":home["Base"]}
    axes = ["X", "Y", "Z"]
    for i, joint in enumerate(LAYOUT["Joints"], 1):
        parent, child = joint["Parent"], joint["Child"]
        offset = home[child].translation-home[parent].translation
        rotation = Matrix.Rotation(np.deg2rad(float(row[f"J{i}_deg"])), 4, axes[joint["Axis"]])
        pose[child] = pose[parent] @ Matrix.Translation(offset) @ rotation
    for i, name in enumerate(("JawLeft", "JawRight"), 1):
        offset = home[name].translation-home["ToolCarrier"].translation
        offset.y -= np.sign(offset.y) * float(row[f"Jaw{i}Travel_m"])
        pose[name] = pose["ToolCarrier"] @ Matrix.Translation(offset)
    return {name: matrix @ home[name].inverted() for name,matrix in pose.items()}


def linear_channel(value):
    return value/12.92 if value <= .04045 else ((value+.055)/1.055)**2.4


def surface(name, color, finish):
    metallic, rough, coat = {
        "Paint": (.37, .34, .2), "Steel": (.79, .26, .12),
        "Polished": (.96, .24, .08), "Aluminum": (.78, .33, .13),
        "Anodized": (.53, .36, .12), "Rubber": (.06, .58, 0),
        "Workpiece": (.05, .29, .25), "Bench": (.34, .50, .09),
    }[finish]
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    shader = material.node_tree.nodes.get("Principled BSDF")
    shader.inputs["Base Color"].default_value = tuple(map(linear_channel, color)) + (1.0,)
    shader.inputs["Metallic"].default_value = metallic
    shader.inputs["Roughness"].default_value = rough
    shader.inputs["Coat Weight"].default_value = coat
    if finish in ("Paint", "Rubber"):
        nodes = material.node_tree.nodes
        links = material.node_tree.links
        texture = nodes.new("ShaderNodeTexNoise")
        texture.inputs["Scale"].default_value = 620 if finish == "Paint" else 150
        texture.inputs["Detail"].default_value = 2.2
        bump = nodes.new("ShaderNodeBump")
        bump.inputs["Strength"].default_value = .13
        bump.inputs["Distance"].default_value = .00022
        links.new(texture.outputs["Fac"], bump.inputs["Height"])
        links.new(bump.outputs["Normal"], shader.inputs["Normal"])
    return material


def part_mesh(name):
    with (DETAIL / "meshes" / (name + ".stl")).open("rb") as file:
        file.read(80)
        count = int.from_bytes(file.read(4), "little")
        triangles = np.frombuffer(file.read(), dtype=STL_RECORD, count=count)["points"]
    coords = triangles.reshape(-1, 3)
    _, unique_ids, indices = np.unique(np.round(coords, 7), axis=0, return_index=True, return_inverse=True)
    faces = indices.reshape(-1, 3)
    faces = faces[(faces[:,0] != faces[:,1]) & (faces[:,1] != faces[:,2]) & (faces[:,0] != faces[:,2])]
    mesh = bpy.data.meshes.new(name + " CAD")
    mesh.from_pydata(coords[unique_ids].tolist(), [], faces.tolist())
    mesh.validate()
    edits = bmesh.new()
    edits.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(edits, faces=list(edits.faces))
    for face in edits.faces:
        face.smooth = True
    for edge in edits.edges:
        if edge.is_manifold and edge.calc_face_angle() > .56:
            edge.smooth = False
    edits.to_mesh(mesh)
    edits.free()
    part = PARTS[name]
    color = part["Color"]
    finish = part.get("Material", "Paint" if color[0] > .65 else "Anodized")
    mesh.materials.append(surface(name, color, finish))
    return mesh


def add_box(name, center, dimensions, material, bevel):
    bpy.ops.mesh.primitive_cube_add(size=1, location=center)
    obj = bpy.context.object
    obj.name = name
    obj.dimensions = dimensions
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    obj.data.materials.append(material)
    edge = obj.modifiers.new("Soft edges", "BEVEL")
    edge.width = bevel
    edge.segments = 4
    obj.modifiers.new("Weighted normals", "WEIGHTED_NORMAL")
    return obj


def point_at(obj, target):
    obj.rotation_euler = (Vector(target)-obj.location).to_track_quat("-Z", "Y").to_euler()


def area_light(name, center, target, power, size, color):
    light = bpy.data.lights.new(name, "AREA")
    light.energy = power
    light.shape = "DISK"
    light.size = size
    light.color = color
    obj = bpy.data.objects.new(name, light)
    bpy.context.collection.objects.link(obj)
    obj.location = center
    point_at(obj, target)


def camera(name, position, target, scale):
    data = bpy.data.cameras.new(name)
    data.type = "ORTHO"
    data.ortho_scale = scale
    data.clip_start = .005
    data.clip_end = 20
    obj = bpy.data.objects.new(name, data)
    bpy.context.collection.objects.link(obj)
    obj.location = position
    point_at(obj, target)
    return obj


def choose_gpu(scene):
    preferences = bpy.context.preferences.addons["cycles"].preferences
    for backend in ("OPTIX", "CUDA"):
        try:
            preferences.compute_device_type = backend
            preferences.refresh_devices()
        except (RuntimeError, TypeError, ValueError):
            continue
        selected = [device for device in preferences.devices if device.type == backend]
        if selected:
            for device in preferences.devices:
                device.use = device in selected
            scene.cycles.device = "GPU"
            print("Render device:", selected[0].name, flush=True)
            return
    scene.cycles.device = "CPU"


def render(scene, view, file, width, height):
    scene.camera = view
    scene.render.resolution_x = width
    scene.render.resolution_y = height
    scene.render.filepath = str(RENDERS / file)
    bpy.ops.render.render(write_still=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--draft", action="store_true")
    options = parser.parse_args()
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    meshes = {name: part_mesh(name) for name in PARTS}
    row = sample_pose()
    group_delta = group_transforms(row)
    objects = {}
    for item in INSTANCES:
        obj = bpy.data.objects.new(item["Name"], meshes[item["Part"]])
        bpy.context.collection.objects.link(obj)
        obj.matrix_world = group_delta[item["Group"]] @ cad_transform(item)
        objects[item["Name"]] = obj
    cube_position = Vector([float(row[f"Cube{a}_m"]) for a in "XYZ"])
    cube = add_box("40 mm test cube", cube_position, (.04, .04, .04),
                   surface("Blue workpiece", (.14, .56, .82), "Workpiece"), .00045)
    add_box("Workcell table", (.15, .11, -.021), (.86, .72, .042),
            surface("Dark machine table", (.30, .35, .40), "Bench"), .008)
    add_box("Studio floor", (0, 0, -.100), (200, 200, .02),
            surface("Studio floor", (.23, .26, .30), "Bench"), .005)
    area_light("Softbox key", (.34, -.43, .77), (.08, .03, .15), 44, .55, (0.96, .98, 1.0))
    area_light("Softbox rim", (-.35, .38, .61), (.06, .12, .15), 56, .47, (.69, .81, 1))
    area_light("Warm fill", (.52, .37, .31), (.16, .12, .14), 17, .40, (1, .92, .84))
    area_light("Front strip", (-.18, -.41, .28), (.13, .05, .18), 12, .33, (1, .98, .95))
    scene.world = bpy.data.worlds.new("Studio ambient")
    scene.world.use_nodes = True
    scene.world.node_tree.nodes["Background"].inputs[0].default_value = (.21, .25, .31, 1)
    scene.world.node_tree.nodes["Background"].inputs[1].default_value = .27
    scene.render.engine = "CYCLES"
    choose_gpu(scene)
    scene.cycles.samples = 20 if options.draft else 72
    scene.cycles.use_denoising = True
    scene.cycles.adaptive_threshold = .022 if options.draft else .009
    scene.cycles.max_bounces = 7
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.view_settings.exposure = -.55
    scene.render.image_settings.file_format = "PNG"
    scene.render.resolution_percentage = 55 if options.draft else 100
    overview = camera("Robot three-quarter", (.62, -.77, .50), (.113, .051, .155), .49)
    grip_target = cube_position + Vector((0, -.010, .053))
    grip_view = camera("Gripper and guides", grip_target+Vector((.23,-.25,.11)), grip_target, .208)
    suffix = "-draft" if options.draft else ""
    render(scene, overview, f"robot{suffix}.png", 1680, 1400)
    render(scene, grip_view, f"gripper{suffix}.png", 1580, 1320)
    if not options.draft:
        open_pose = {**row, "Jaw1Travel_m":"0", "Jaw2Travel_m":"0"}
        opened = group_transforms(open_pose)
        for item in INSTANCES:
            if item["Group"] in ("JawLeft", "JawRight"):
                objects[item["Name"]].matrix_world = opened[item["Group"]] @ cad_transform(item)
        cube.hide_render = True
        open_target = grip_target + Vector((0,-.006,-.009))
        open_view = camera("Jaw travel detail", open_target+Vector((.30,-.09,.08)), open_target, .185)
        render(scene, open_view, "gripper-open.png", 1580, 1320)


if __name__ == "__main__":
    main()
