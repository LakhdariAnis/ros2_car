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


def lower_arm(scene):
    """The car's file hangs its arm 7 cm above the body; lower the arm onto the body."""
    for g in scene.geometry.values():
        if g.bounds[0][1] > 0.12:
            g.apply_translation([0, -0.07, 0])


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
    if paint:
        paint(scene)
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


# ---- Timimoun tea cup ------------------------------------------------------------------
def upright_panel():
    """590 x 550 px side panel: yellow, Arabic title, sand mound with two palms, green band."""
    w, h = 590, 550
    im = Image.new('RGB', (w, h), (244, 196, 30))
    d = ImageDraw.Draw(im)
    d.rectangle([0, h - 70, w, h], fill=(20, 130, 60))                      # green band at the bottom
    d.ellipse([w / 2 - 230, h - 190, w / 2 + 230, h - 30], fill=(214, 160, 90))  # sand mound
    d.rectangle([0, h - 70, w, h], fill=(20, 130, 60))
    for px, ph in ((w / 2 - 70, 150), (w / 2 + 60, 190)):                    # two palm trees
        top = h - 150 - ph
        d.line([px, h - 140, px + 10, top], fill=(110, 70, 30), width=9)
        for a in range(-70, 71, 35):
            ex = px + 10 + 70 * math.sin(math.radians(a))
            ey = top + 45 - 45 * math.cos(math.radians(a))
            d.line([px + 10, top, ex, ey], fill=(20, 110, 40), width=10)
    f = ImageFont.truetype(KUFI, 80)
    d.text((w / 2, 110), 'شاي', font=f, fill=(170, 30, 30), anchor='mm', language='ar')
    d.text((w / 2, 200), 'تيميمون', font=f, fill=(170, 30, 30), anchor='mm', language='ar')
    d.text((w / 2, 285), 'TIMIMOUN TEA', font=ImageFont.truetype(KUFI, 40), fill=(90, 50, 10), anchor='mm')
    return im


def flat_colors(scene):
    """Drop the textures (the car's file repeats one 600 kB texture 156 times) and keep each part's colour."""
    for key, g in list(scene.geometry.items()):  # also thin the 1.8 million triangles to about 25 %
        color = g.visual.material.main_color
        if len(g.faces) > 200:
            g = g.simplify_quadric_decimation(face_count=len(g.faces) // 4)
        g.visual = trimesh.visual.ColorVisuals(mesh=g, face_colors=color)
        scene.geometry[key] = g


def paint_cup(scene):
    for k, g in scene.geometry.items():
        if k.startswith('cup'):
            tex = g.visual.material.baseColorTexture.convert('RGB')
            a = np.array(tex).astype(int)
            brown = ~((a[..., 0] > 190) & (a[..., 1] > 170))              # not cream: the printed brown
            a[brown] = (244, 196, 30)
            a[~brown] = (255, 255, 255)
            tex = Image.fromarray(a.astype(np.uint8))
            panel = upright_panel()
            tex.paste(panel.rotate(90, expand=True), (20, 420))            # lower-left panel
            tex.paste(panel.rotate(-90, expand=True), (440, 10))             # upper-right panel
            g.visual.material.baseColorTexture = tex
        elif k.startswith('lid'):
            g.visual.material.baseColorTexture = Image.new('RGB', (64, 64), (255, 255, 255))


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


if __name__ == '__main__':
    build('egg_portal_gun', 'portal_gun_rick_and_morty.glb', 0.32, long_axis='x')
    build('egg_pickle_rick', 'pickle_rick_multiversus.glb', 0.40, up='y', yaw=-90,
          drop=('Object_1', 'Object_2', 'Object_3', 'Object_4', 'Object_5'))
    build('egg_zippo', 'zippo_lighter.glb', 0.058, up='y', drop=('flame', 'spark', 'wick_emit'))
    build('egg_timimoun_cup', 'paper_coffee_cup.glb', 0.12, up='y', paint=paint_cup)
    build('egg_books', 'books_and_magazines.glb', 0.24, long_axis='x')
    build('egg_tony_frame', 'fancy_picture_frame.glb', 0.5, long_axis='y', paint=paint_frame)
    build('egg_coffee_machine', 'free_stylized_coffee_machine_3d_model.glb', 0.32, up='y')
    build('egg_sleeping_cat', 'sleeping_cat_on_the_bed_1_-_3d_scan.glb', 0.5, up='y', long_axis='x')
    build('egg_old_car', 'robotic-car-with-arm.glb', 0.30, up='y', paint=flat_colors, pre=lower_arm)
