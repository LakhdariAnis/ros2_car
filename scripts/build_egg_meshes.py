#!/usr/bin/env python3
"""Turn the Sketchfab GLB files of the easter eggs into ready world models (step 208b).

Each model gets: parts removed (rat, flame, outlines), turned upright (Z up), scaled to a real
size in metres, centred on x/y with its bottom at z = 0, textures repainted where Anis asked.
Run with a venv that has trimesh numpy pillow DracoPy:
  python3 scripts/build_egg_meshes.py ~/Downloads/ros2
Visual only: the models have no collision, so the lidar and the map never see them.
"""
import math
import os
import sys

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

SRC = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/Downloads/ros2')
MODELS = os.path.join(os.path.dirname(__file__), '..', 'ws/src/ros2_car_description/models')
KUFI = '/usr/share/fonts/noto/NotoKufiArabic-Bold.ttf'
if not os.path.exists(KUFI):
    KUFI = '/usr/share/fonts/noto/NotoKufiArabic-Regular.ttf'


def rot_x(deg):
    return trimesh.transformations.rotation_matrix(math.radians(deg), [1, 0, 0])


def rot_z(deg):
    return trimesh.transformations.rotation_matrix(math.radians(deg), [0, 0, 1])


def drop_arm(scene):
    """The car's file has a robot arm floating 7 cm above the body, not joined to it; leave it out."""
    for key in [k for k, g in scene.geometry.items() if g.bounds[1][1] > 0.1]:
        scene.delete_geometry(key)


def build(name, glb, size, up='z', yaw=0, drop=(), long_axis=None, paint=None, pre=None):
    """size = height in m when long_axis is None, else the length along that axis (x/y/z)."""
    scene = trimesh.load(os.path.join(SRC, glb), force='scene')
    flat = trimesh.Scene()  # bake every node's transform, skipping the dropped parts
    for node in scene.graph.nodes_geometry:
        tf, key = scene.graph[node]
        if not any(d in key for d in drop):
            g = scene.geometry[key].copy()
            g.apply_transform(tf)
            flat.add_geometry(g, geom_name=f'{key}_{node}')
    scene = flat
    if pre:
        pre(scene)
    if up == 'y':
        scene.apply_transform(rot_x(90))
    scene.apply_transform(rot_z(yaw))
    b = scene.bounds
    ext = b[1] - b[0]
    ref = ext['xyz'.index(long_axis)] if long_axis else ext[2]
    scene.apply_scale(size / ref)
    b = scene.bounds
    scene.apply_translation([-(b[0][0] + b[1][0]) / 2, -(b[0][1] + b[1][1]) / 2, -b[0][2]])
    baked = trimesh.Scene()  # move, turn and scale the vertices themselves, so paint() sees final metres
    for node in scene.graph.nodes_geometry:
        tf, key = scene.graph[node]
        g = scene.geometry[key].copy()
        g.apply_transform(tf)
        baked.add_geometry(g, geom_name=key)
    scene = baked
    if paint:
        scene = paint(scene) or scene
    out = os.path.join(MODELS, name)
    os.makedirs(os.path.join(out, 'meshes'), exist_ok=True)
    scene.export(os.path.join(out, 'meshes', name + '.glb'))
    with open(os.path.join(out, 'model.sdf'), 'w') as f:
        f.write(f'''<?xml version="1.0"?>
<!-- {name}: easter egg for the talk. Visual only (no collision), so the lidar never sees it.
     Origin: middle of the footprint, bottom at z = 0. Made by scripts/build_egg_meshes.py. -->
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <geometry><mesh><uri>meshes/{name}.glb</uri></mesh></geometry>
      </visual>
    </link>
  </model>
</sdf>
''')
    with open(os.path.join(out, 'model.config'), 'w') as f:
        f.write(f'<?xml version="1.0"?>\n<model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>\n')
    print(name, (scene.bounds[1] - scene.bounds[0]).round(3))


def set_texture(scene, key, img):
    for k, g in scene.geometry.items():
        if key in k:
            g.visual.material.baseColorTexture = img


# ---- Pickle Rick, sitting -----------------------------------------------------------------
# The file is a rigged character (a skeleton moves the skin). Its rest pose is a fighting stance.
# These turns (degrees, about each joint's own x, y, z) make him sit with legs forward, arms down.
SIT = {'fml_un_pickle_L_upleg_451': (80, 0, 0), 'fml_un_pickle_R_upleg_469': (-80, 0, -40),
       'fml_un_pickle_L_uparm_305': (0, 0, 60), 'fml_un_pickle_R_uparm_343': (0, 0, 60)}


def skinned_positions(path, mesh_node, turns):
    """World positions of a skinned mesh after turning some joints (linear blend skinning)."""
    import pygltflib
    from scipy.spatial.transform import Rotation
    g = pygltflib.GLTF2().load(path)
    blob = g.binary_blob()
    kinds = {5126: np.float32, 5123: np.uint16, 5121: np.uint8, 5125: np.uint32}
    width = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4, 'MAT4': 16}

    def acc(i):
        a = g.accessors[i]
        bv = g.bufferViews[a.bufferView]
        dt, n = np.dtype(kinds[a.componentType]), width[a.type]
        stride = bv.byteStride or dt.itemsize * n
        raw = np.frombuffer(blob, np.uint8, count=stride * (a.count - 1) + dt.itemsize * n,
                            offset=(bv.byteOffset or 0) + (a.byteOffset or 0))
        rows = np.lib.stride_tricks.as_strided(raw, (a.count, dt.itemsize * n), (stride, 1))
        return rows.copy().view(dt).reshape(a.count, n)

    parent = {c: i for i, n in enumerate(g.nodes) for c in (n.children or [])}
    world = {}

    def node_world(i):
        if i not in world:
            n = g.nodes[i]
            m = np.eye(4)
            if n.matrix:
                m = np.array(n.matrix).reshape(4, 4).T
            else:
                rot = Rotation.from_quat(n.rotation or [0, 0, 0, 1])
                if n.name in turns:
                    rot = rot * Rotation.from_euler('xyz', turns[n.name], degrees=True)
                m[:3, :3] = rot.as_matrix() * np.array(n.scale or [1, 1, 1])
                m[:3, 3] = n.translation or [0, 0, 0]
            world[i] = node_world(parent[i]) @ m if i in parent else m
        return world[i]

    node = g.nodes[mesh_node]
    skin = g.skins[node.skin]
    inv_bind = acc(skin.inverseBindMatrices).reshape(-1, 4, 4).transpose(0, 2, 1)
    joint = np.stack([node_world(j) @ inv_bind[k] for k, j in enumerate(skin.joints)])
    prim = g.meshes[node.mesh].primitives[0]
    v = acc(prim.attributes.POSITION).astype(float)
    v = np.c_[v, np.ones(len(v))]
    ids, w = acc(prim.attributes.JOINTS_0).astype(int), acc(prim.attributes.WEIGHTS_0).astype(float)
    out = sum(w[:, k:k + 1] * np.einsum('nij,nj->ni', joint[ids[:, k]], v) for k in range(4))
    return out[:, :3]


def sit_rick(scene):
    (key, body), = [(k, g) for k, g in scene.geometry.items() if k.startswith('Object_0')]
    pos = skinned_positions(os.path.join(SRC, 'pickle_rick_multiversus.glb'), 7, SIT)
    assert len(pos) == len(body.vertices), 'vertex order differs from the file'
    body.vertices = pos


# ---- Timimoun tea cup ------------------------------------------------------------------
def cup_label(w, h):
    """The printed label, unrolled flat: w = all the way round the cup, h = bottom to top.
    The design is printed twice (front and back): Arabic name, palms on a sand mound, green band."""
    im = Image.new('RGB', (w, h), (246, 196, 26))
    d = ImageDraw.Draw(im)
    d.rectangle([0, h * 0.86, w, h], fill=(18, 128, 58))                    # green band at the bottom
    d.rectangle([0, h * 0.84, w, h * 0.86], fill=(255, 255, 255))
    title = ImageFont.truetype(KUFI, int(h * 0.12))
    small = ImageFont.truetype(NOTO + 'NotoSans-Bold.ttf', int(h * 0.055))
    for cx in (w * 0.25, w * 0.75):
        d.text((cx, h * 0.16), 'شاي تيميمون', font=title, fill=(165, 25, 25), anchor='mm',
               direction='rtl', language='ar')
        d.text((cx, h * 0.30), 'TIMIMOUN', font=small, fill=(110, 60, 10), anchor='mm')
        d.chord([cx - w * 0.17, h * 0.62, cx + w * 0.17, h * 1.05], 180, 360, fill=(222, 165, 92))  # sand
        for px, ph, lean in ((cx - w * 0.05, 0.30, -1), (cx + w * 0.05, 0.36, 1)):     # two palms
            base, top = h * 0.70, h * (0.70 - ph)
            tx = px + lean * w * 0.012
            d.line([px, base, tx, top], fill=(115, 72, 30), width=max(3, int(w * 0.008)))
            for a in (-75, -40, -10, 10, 40, 75):
                r = w * 0.06
                ex = tx + r * math.sin(math.radians(a))
                ey = top + r * 0.55 - r * math.cos(math.radians(a)) * 0.55
                d.line([tx, top, ex, ey], fill=(25, 115, 45), width=max(4, int(w * 0.011)))
    return im


def paint_cup(scene):
    """Paint the cup body by its real shape: every texel of the body texture learns which point of
    the cup surface it lands on (angle round the cup and height), then takes that point's colour
    from the unrolled label. So the text is straight and the right way round wherever the UVs go."""
    for k, g in scene.geometry.items():
        if k.startswith('lid'):
            g.visual.material.baseColorTexture = Image.new('RGB', (64, 64), (250, 250, 250))
            continue
        tex = g.visual.material.baseColorTexture
        tw, th = tex.size
        out = np.zeros((th, tw, 3), np.uint8)
        out[:] = (246, 196, 26)
        v, f, uv = g.vertices, g.faces, g.visual.uv
        z0, z1 = v[:, 2].min(), v[:, 2].max()
        lw, lh = 2400, 1100
        label = np.array(cup_label(lw, lh))
        ang = np.arctan2(v[:, 1], v[:, 0])
        normals = g.face_normals
        for face, n in zip(f, normals):
            p = uv[face] * [tw, th]
            p[:, 1] = th - p[:, 1]                                          # image rows go down
            a = ang[face].copy()
            a[a - a[0] > math.pi] -= 2 * math.pi                            # one side of the seam
            a[a - a[0] < -math.pi] += 2 * math.pi
            radial = n[:2] @ (v[face, :2].mean(0) / (np.linalg.norm(v[face, :2].mean(0)) + 1e-9))
            outside = radial > 0.3
            x0, y0 = np.floor(p.min(0)).astype(int)
            x1, y1 = np.ceil(p.max(0)).astype(int)
            xs, ys = np.meshgrid(np.arange(x0, x1 + 1), np.arange(y0, y1 + 1))
            q = np.stack([xs.ravel() + 0.5, ys.ravel() + 0.5], 1)
            m = np.array([p[1] - p[0], p[2] - p[0]]).T
            if abs(np.linalg.det(m)) < 1e-9:
                continue
            bc = np.linalg.solve(m, (q - p[0]).T).T
            bary = np.c_[1 - bc.sum(1), bc]
            inside = (bary >= -0.02).all(1)
            q, bary = q[inside].astype(int), bary[inside]
            ok = (q[:, 0] >= 0) & (q[:, 0] < tw) & (q[:, 1] >= 0) & (q[:, 1] < th)
            q, bary = q[ok], bary[ok]
            if not outside:
                out[q[:, 1], q[:, 0]] = (250, 250, 250)                     # inside and bottom: white
                continue
            col = ((bary @ a) / (2 * math.pi) % 1 * lw).astype(int) % lw     # round the cup, left to right
            row = ((z1 - bary @ v[face, 2]) / (z1 - z0) * (lh - 1)).astype(int).clip(0, lh - 1)
            out[q[:, 1], q[:, 0]] = label[row, col]
        g.visual.material.baseColorTexture = Image.fromarray(out)


def flat_colors(scene):
    """The file has 156 parts. Parts with a plain colour are joined per colour into one mesh with a
    material of that colour (Gazebo ignores per-vertex colours, so it must be a material).
    Parts with a texture keep it (trimesh saves it as PNG; Gazebo cannot read the file's WebP)."""
    groups, joined = {}, trimesh.Scene()
    for key, g in scene.geometry.items():
        mat = g.visual.material
        if getattr(mat, 'baseColorTexture', None) is not None:
            joined.add_geometry(g, geom_name=key)
        else:
            groups.setdefault(tuple(int(c) for c in mat.main_color), []).append(g)
    for i, (color, parts) in enumerate(groups.items()):
        m = trimesh.util.concatenate([trimesh.Trimesh(p.vertices, p.faces, process=False) for p in parts])
        m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(
            baseColorFactor=color, metallicFactor=0.0, roughnessFactor=0.6))
        joined.add_geometry(m, geom_name=f'part_{i}')
    return joined


# ---- framed Tony Soprano ----------------------------------------------------------------
def paint_frame(scene):
    for g in scene.geometry.values():
        tex = g.visual.material.baseColorTexture.convert('RGB')
        photo = Image.open(os.path.join(SRC, 'Tony Soprano.webp')).convert('RGB')
        photo = photo.crop((0, 20, 1080, 860))                              # the aperture is landscape
        x0, y0, x1, y1 = 128, 112, 624, 750
        # the mesh maps the texture turned by 90 degrees and upside down
        photo = photo.rotate(90, expand=True).transpose(Image.FLIP_TOP_BOTTOM).resize((x1 - x0, y1 - y0))
        tex.paste(photo, (x0, y0))
        g.visual.material.baseColorTexture = tex


# ---- old enamel workshop sign (style of the "Teleboutique" wall sign Anis showed) --------
NOTO = '/usr/share/fonts/noto/'


def blotches(rng, shape, blur, cut):
    """Soft random patches in 0..1 covering about (1 - cut) of the area: blurred noise above a quantile."""
    from PIL import ImageFilter
    noise = Image.fromarray((rng.random(shape) * 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(blur))
    n = np.array(noise, float)
    t = np.quantile(n, cut)
    return np.clip(3 * (n - t) / (n.max() - t + 1e-9), 0, 1)


def make_sign():
    from PIL import ImageFilter
    w, h = 900, 1200                                                       # 0.6 x 0.8 m board
    rng = np.random.default_rng(208)
    im = Image.new('RGB', (w, h), (238, 234, 220))
    d = ImageDraw.Draw(im)
    blue, red, black = (30, 60, 150), (200, 30, 30), (25, 25, 25)
    for x in range(10, w - 30, 46):                                        # blue dashed border
        d.rectangle([x, 12, x + 26, 38], fill=blue)
        d.rectangle([x, h - 38, x + 26, h - 12], fill=blue)
    for y in range(10, h - 30, 46):
        d.rectangle([12, y, 38, y + 26], fill=blue)
        d.rectangle([w - 38, y, w - 12, y + 26], fill=blue)
    d.text((w / 2, 300), 'ورشة', font=ImageFont.truetype(NOTO + 'NotoNaskhArabic-Bold.ttf', 300),
           fill=black, anchor='mm', direction='rtl', language='ar')
    d.text((w / 2, 560), 'ATELIER', font=ImageFont.truetype(NOTO + 'NotoSans-BlackItalic.ttf', 130), fill=blue, anchor='mm')
    d.polygon([(250, 660), (560, 660), (560, 640), (650, 680), (560, 720), (560, 700), (250, 700)], fill=red)  # arrow
    d.text((w / 2, 800), 'تصليح، لحام، طباعة', font=ImageFont.truetype(NOTO + 'NotoNaskhArabic-Bold.ttf', 62),
           fill=black, anchor='mm', direction='rtl', language='ar')
    d.text((w / 2, 900), 'MÉCANIQUE / SOUDURE / IMPRESSION 3D', font=ImageFont.truetype(NOTO + 'NotoSans-Bold.ttf', 36),
           fill=black, anchor='mm')
    d.polygon([(560, 1000), (300, 1000), (300, 980), (210, 1020), (300, 1060), (300, 1040), (560, 1040)], fill=red)
    a = np.array(im, float)
    a *= (0.93 + 0.07 * blotches(rng, (h, w), 12, 0.3))[..., None]           # uneven enamel
    stain = blotches(rng, (h, w), 40, 0.7)                                 # brown water stains
    a = a * (1 - 0.6 * stain[..., None]) + np.array([170, 125, 70]) * 0.6 * stain[..., None]
    chips = blotches(rng, (h, w), 7, 0.95)                                  # paint chipped to rusty metal
    rust = np.array([120, 70, 35]) * (0.8 + 0.4 * rng.random((h, w, 1)))
    a = a * (1 - chips[..., None]) + rust * chips[..., None]
    streak = np.array(Image.fromarray((chips * 255).astype(np.uint8)).filter(ImageFilter.BoxBlur(2)), float) / 255
    for _ in range(60):                                                     # rust runs down from the chips
        streak[1:] = np.maximum(streak[1:], streak[:-1] * 0.985)
    a = a * (1 - 0.35 * streak[..., None]) + np.array([140, 90, 50]) * 0.35 * streak[..., None]
    edge = np.zeros((h, w))
    edge[:, :25] = edge[:, -25:] = 1
    edge[:25] = edge[-25:] = 1
    a = a * (1 - 0.6 * edge[..., None] * blotches(rng, (h, w), 4, 0.5)[..., None])  # worn, dark edges
    out = os.path.join(MODELS, 'egg_workshop_sign')
    os.makedirs(os.path.join(out, 'materials', 'textures'), exist_ok=True)
    Image.fromarray(np.clip(a, 0, 255).astype(np.uint8)).save(os.path.join(out, 'materials', 'textures', 'sign.png'))
    with open(os.path.join(out, 'model.config'), 'w') as f:
        f.write('<?xml version="1.0"?>\n<model><name>egg_workshop_sign</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>\n')
    with open(os.path.join(out, 'model.sdf'), 'w') as f:
        f.write('''<?xml version="1.0"?>
<!-- Old enamel wall sign "ورشة" (workshop), 0.6 x 0.8 m, drawn by scripts/build_egg_meshes.py.
     It faces +x of its own frame; the origin is the middle of its back. Visual only. -->
<sdf version="1.9">
  <model name="egg_workshop_sign">
    <static>true</static>
    <link name="link">
      <visual name="sign">
        <pose>0.006 0 0 0 0 0</pose>
        <geometry><box><size>0.012 0.6 0.8</size></box></geometry>
        <material><diffuse>1 1 1 1</diffuse><pbr><metal>
          <albedo_map>model://egg_workshop_sign/materials/textures/sign.png</albedo_map>
          <roughness>0.5</roughness><metalness>0</metalness></metal></pbr></material>
      </visual>
    </link>
  </model>
</sdf>
''')
    print('egg_workshop_sign')


if __name__ == '__main__':
    make_sign()
    build('egg_portal_gun', 'portal_gun_rick_and_morty.glb', 0.32, long_axis='x')
    build('egg_pickle_rick', 'pickle_rick_multiversus.glb', 0.30, up='y', yaw=-90, pre=sit_rick,
          drop=('Object_1', 'Object_2', 'Object_3', 'Object_4', 'Object_5'))
    build('egg_zippo', 'zippo_lighter.glb', 0.058, up='y', drop=('flame', 'spark', 'wick_emit'))
    build('egg_timimoun_cup', 'paper_coffee_cup.glb', 0.12, up='y', paint=paint_cup)
    build('egg_books', 'books_and_magazines.glb', 0.24, long_axis='x')
    build('egg_tony_frame', 'fancy_picture_frame.glb', 0.5, long_axis='y', paint=paint_frame)
    build('egg_coffee_machine', 'free_stylized_coffee_machine_3d_model.glb', 0.32, up='y')
    build('egg_sleeping_cat', 'sleeping_cat_on_the_bed_1_-_3d_scan.glb', 0.5, up='y', long_axis='x')
    build('egg_old_car', 'robotic-car-with-arm.glb', 0.30, up='y', long_axis='y', paint=flat_colors, pre=drop_arm)
