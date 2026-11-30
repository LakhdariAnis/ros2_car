# Build the car's 3D meshes from the ZEERY Sketchfab model (CC BY 4.0, eltayerkebulan).
# The download holds two robots (red and white) with "ZEERY" lettering. This keeps the
# red one, paints the lettering in the body colour, turns the front to +x, puts the
# floor at z = 0, scales it to 0.66 x 0.52 m, paints it slate blue with cyan LEDs and
# writes one body GLB plus one GLB per wheel (centred on its axle, so it can spin).
# GLB files are Y-up (glTF rule): the URDF rolls each visual 90 degrees to stand it up.
#
# Run headless (on this machine without the outside PYTHONPATH, or Blender loads the
# wrong Python):
#   env -u PYTHONPATH PATH=/usr/bin:/bin blender -b --factory-startup \
#     --python scripts/build_car_mesh.py -- <unzipped>/scene.gltf ws/src/ros2_car_description/meshes
import bpy, sys, math, json, mathutils

BODY = '#3E4C5E'  # slate blue, matte
LED = '#2EC4E6'  # cyan
args = sys.argv[sys.argv.index('--') + 1:]
src, out = args[0], args[1]
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=src)
sc = bpy.context.scene


def wb(o):
    pts = [o.matrix_world @ mathutils.Vector(c) for c in o.bound_box]
    return [min(p[i] for p in pts) for i in range(3)], [max(p[i] for p in pts) for i in range(3)]


def mat(o): return {s.material.name for s in o.material_slots if s.material}


meshes = [o for o in sc.objects if o.type == 'MESH']
drop = []
for o in meshes:
    mn, mx = wb(o)
    if (mn[0] + mx[0]) / 2 < 0.25 or mat(o) & {'Material_46'}:  # the white twin robot
        drop.append(o)
    # Lettering sits in cut-outs of the shell: paint it body colour instead of deleting it (that leaves holes).
    elif mat(o) & {'Metal_3', 'Plastic_2'} or (mat(o) & {'Metal_2', 'Plastic'} and max(b - a for a, b in zip(mn, mx)) < 0.03 and mn[2] > -0.65):
        for s in o.material_slots: s.material = bpy.data.materials['Metal']
keep = [o for o in meshes if o not in drop]
# Bake world transforms into the meshes, unparent, then delete everything else.
for o in keep:
    mw = o.matrix_world.copy(); o.parent = None; o.matrix_world = mw
bpy.ops.object.select_all(action='DESELECT')
for o in sc.objects:
    if o not in keep: o.select_set(True)
bpy.ops.object.delete()
for o in keep:
    o.data = o.data.copy()  # instanced meshes share data; make each unique before applying
bpy.ops.object.select_all(action='SELECT')
bpy.context.view_layer.objects.active = keep[0]
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
# Front = from the B/D axle middle to the A/C axle middle (camera window end).
yaw = math.atan2(-1.138, -0.2195)
cx, cy, floor = 1.269, -0.6855, -1.3459
R = mathutils.Matrix.Rotation(-yaw, 4, 'Z') @ mathutils.Matrix.Translation((-cx, -cy, -floor))
for o in keep: o.data.transform(R); o.data.update()
bpy.context.view_layer.update()
lo = [min(wb(o)[0][i] for o in keep) for i in range(3)]; hi = [max(wb(o)[1][i] for o in keep) for i in range(3)]
L, W = hi[0] - lo[0], hi[1] - lo[1]
s = min(0.66 / L, 0.52 / W)
S = mathutils.Matrix.Scale(s, 4) @ mathutils.Matrix.Translation((-(hi[0] + lo[0]) / 2, -(hi[1] + lo[1]) / 2, 0))
for o in keep: o.data.transform(S); o.data.update()
bpy.context.view_layer.update()

# Wheels: the tyres (Plastic_1) give each wheel's centre; every small part around it
# (rim, hub cap, axle stub) spins with it.
tyres = [o for o in keep if mat(o) == {'Plastic_1'} and len(o.data.polygons) > 20000]
assert len(tyres) == 4, f'expected 4 tyres, found {len(tyres)}'
wheels = {}
for t in tyres:
    mn, mx = wb(t)
    c = [(a + b) / 2 for a, b in zip(mn, mx)]
    name = ('front' if c[0] > 0 else 'rear') + ('_left' if c[1] > 0 else '_right')
    parts = [o for o in keep if all(abs((a + b) / 2 - ci) < 0.1 and b - a < 0.2 for a, b, ci in zip(*wb(o), c)) and abs(wb(o)[0][1] + wb(o)[1][1]) / 2 > 0.19]
    wheels[name] = (c, mx[2] - mn[2], parts)
body = [o for o in keep if not any(o in p for _, _, p in wheels.values())]
# The plates on top of the roof are modelled facing down. Gazebo hides the back of a
# face, so they vanished and the lidar looked like it floated: flip their down faces.
# Skip the black roof panel below them (its rim faces down on purpose) and the small
# roof letters (facing down keeps them hidden).
flipped = 0
for o in body:
    mn, mx = wb(o)
    if mn[2] < 0.6 or max(b - a for a, b in zip(mn, mx)) < 0.05: continue
    for p in o.data.polygons:
        if p.center.z > 0.6 and p.normal.z < -0.5:
            p.flip(); flipped += 1
    o.data.update()
print('FLIPPED roof faces:', flipped)

hi = [max(wb(o)[1][i] for o in keep) for i in range(3)]
info = {'scale': round(s, 4), 'size_m': [round(L * s, 3), round(W * s, 3), round(hi[2], 3)]}
for name, (c, d, parts) in sorted(wheels.items()):
    info[name] = {'centre': [round(v, 4) for v in c], 'radius': round(d / 2, 4), 'parts': len(parts)}
shell = [o for o in body if 'Metal' in mat(o) and len(o.data.polygons) > 4000]
info['shell'] = [[round(v, 3) for v in wb(o)[0] + wb(o)[1]] for o in shell]
print('INFO', json.dumps(info, indent=1))


def lin(h):
    c = [int(h[i:i + 2], 16) / 255 for i in (1, 3, 5)]
    return [x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c]


M = bpy.data.materials
b = M['Metal'].node_tree.nodes['Principled BSDF']
b.inputs['Base Color'].default_value = (*lin(BODY), 1)
b.inputs['Metallic'].default_value = 0.05
b.inputs['Roughness'].default_value = 0.6
for n in ('Emission', 'Emission_1'):  # the front and back LED strips
    e = M[n].node_tree.nodes['Principled BSDF']
    e.inputs['Emission Color'].default_value = (*lin(LED), 1)
    e.inputs['Emission Strength'].default_value = 1.0


def export(objs, path):
    bpy.ops.object.select_all(action='DESELECT')
    for o in objs: o.select_set(True)
    bpy.ops.export_scene.gltf(filepath=path, export_format='GLB', export_yup=True, use_selection=True)


export(body, f'{out}/zeery_body.glb')
for name, (c, _, parts) in wheels.items():
    T = mathutils.Matrix.Translation([-v for v in c])  # wheel centre to the origin
    for o in parts: o.data.transform(T); o.data.update()
    export(parts, f'{out}/zeery_wheel_{name}.glb')
