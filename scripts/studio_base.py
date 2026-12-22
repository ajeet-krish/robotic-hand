#!/usr/bin/env python3
"""studio_base.py - reusable headless Blender studio rendering framework.

Designed for Blender 4.2+ / 5.x (validated on Blender 5.2.3 LTS) with Cycles
Metal GPU, 256 adaptive samples, OpenImageDenoise (Albedo + Normal) and AgX
"Medium High Contrast" color management.

Sections
--------
1. Color / math helpers (sRGB hex to linear, Kelvin to light RGB)
2. Render + color management setup (Metal GPU, OIDN, AgX)
3. Two switchable studio presets: dark_studio and light_editorial
4. Seamless cyclorama / shadow-catcher stage construction
5. Procedural PBR material library (14 reusable materials, bevel 0.15-0.35 mm)
6. 3-point + dual rim lighting rig with optional macro catchlight
7. Auto-framing camera helpers (perspective 50/85 mm + orthographic)
8. GLB mesh reader / Blender object factory helpers
9. PNG + WebP output helpers

All lengths in Blender scenes are metres (CAD mm geometry is scaled by 0.001).
"""

import json
import math
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector

# ---------------------------------------------------------------------------
# 1. Color / math helpers
# ---------------------------------------------------------------------------


def srgb_to_linear(c):
    if c <= 0.04045:
        return c / 12.92
    return ((c + 0.055) / 1.055) ** 2.4


def hex_to_linear_rgba(hex_value, alpha=1.0):
    """Convert '#rrggbb' sRGB hex to linear RGBA tuple for Blender sockets."""
    h = hex_value.lstrip("#")
    rgb = [int(h[i : i + 2], 16) / 255.0 for i in (0, 2, 4)]
    return (*[srgb_to_linear(c) for c in rgb], alpha)


def kelvin_to_linear_rgb(kelvin, saturation=0.65):
    """Approximate blackbody light color, softened toward white for studio use."""
    t = max(1000.0, min(40000.0, float(kelvin))) / 100.0
    if t <= 66.0:
        r = 255.0
        g = 99.4708025861 * math.log(t) - 161.1195681661
        b = 0.0 if t <= 19.0 else 138.5177312231 * math.log(t - 10.0) - 305.0447927307
    else:
        r = 329.698727446 * ((t - 60.0) ** -0.1332047592)
        g = 288.1221695283 * ((t - 60.0) ** -0.0755148492)
        b = 255.0
    rgb = [max(0.0, min(255.0, v)) / 255.0 for v in (r, g, b)]
    lin = [srgb_to_linear(v) for v in rgb]
    peak = max(lin) if max(lin) > 1e-6 else 1.0
    lin = [v / peak for v in lin]
    # soften toward white so the studio lights read natural rather than gelled
    lin = [v * (1.0 - saturation) + saturation * v for v in lin]
    lin = [
        v * (1.0 - saturation * 0.35)
        + 1.0 * saturation * 0.35 * (sum(lin) / 3.0) ** 0.25
        for v in lin
    ]
    peak = max(lin) if max(lin) > 1e-6 else 1.0
    return tuple(v / peak for v in lin)


def direction_from_angles(az_deg, el_deg):
    """Unit vector from subject toward camera.

    az = 0 looks from the CAD +Y (palmar) side; az > 0 swings toward +X;
    az = 180 looks from -Y (dorsal); az = -90 looks from -X (radial side).
    el > 0 is above the subject.
    """
    a = math.radians(az_deg)
    e = math.radians(el_deg)
    return Vector((math.sin(a) * math.cos(e), math.cos(a) * math.cos(e), math.sin(e)))


# ---------------------------------------------------------------------------
# 2. Render + color management setup
# ---------------------------------------------------------------------------

DEFAULT_RENDER = dict(
    samples=256,
    adaptive_threshold=0.012,
    adaptive_min_samples=24,
    preview_samples=32,
    view_transform="AgX",
    view_look="AgX - Medium High Contrast",
)


def configure_cycles(
    scene,
    samples=256,
    adaptive_threshold=0.012,
    adaptive_min_samples=24,
    preview=False,
    transparent=False,
    res=(2400, 1800),
    device="GPU",
):
    """Set up Cycles Metal GPU + AgX + OIDN Albedo/Normal denoising."""
    scene.render.engine = "CYCLES"
    scene.render.resolution_x = int(res[0])
    scene.render.resolution_y = int(res[1])
    scene.render.resolution_percentage = 100
    scene.render.pixel_aspect_x = 1.0
    scene.render.pixel_aspect_y = 1.0
    scene.render.film_transparent = bool(transparent)
    scene.render.use_motion_blur = False
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA" if transparent else "RGB"
    scene.render.image_settings.color_depth = "8"
    scene.render.image_settings.compression = 15
    scene.render.use_file_extension = True

    cy = scene.cycles
    cy.device = "CPU"
    if str(device).upper() != "CPU":
        try:
            prefs = bpy.context.preferences.addons["cycles"].preferences
            prefs.compute_device_type = "METAL"
            prefs.get_devices()
            metal = False
            for dev in prefs.devices:
                if dev.type == "METAL":
                    dev.use = True
                    metal = True
                else:
                    dev.use = False
            if metal:
                cy.device = "GPU"
        except Exception as exc:  # pragma: no cover - fallback for non-Metal hosts
            print(f"[studio_base] Metal GPU setup fallback: {exc}")

    cy.samples = int(samples)
    cy.use_adaptive_sampling = True
    cy.adaptive_threshold = float(adaptive_threshold)
    cy.adaptive_min_samples = int(adaptive_min_samples)
    cy.use_denoising = True
    try:
        cy.denoiser = "OPENIMAGEDENOISE"
    except Exception:
        pass
    try:
        cy.denoising_input_passes = "RGB_ALBEDO_NORMAL"
    except Exception:
        pass
    try:
        cy.denoising_prefilter = "FAST"
    except Exception:
        pass
    try:
        cy.denoising_quality = "BALANCED"
    except Exception:
        pass
    try:
        cy.denoising_use_gpu = False
    except Exception:
        pass
    cy.max_bounces = 6
    cy.diffuse_bounces = 2
    cy.glossy_bounces = 4
    cy.transmission_bounces = 6
    cy.transparent_max_bounces = 8
    cy.volume_bounces = 1
    cy.caustics_reflective = False
    cy.caustics_refractive = False
    cy.blur_glossy = 1.0
    cy.use_light_tree = True
    try:
        cy.sample_clamp_indirect = 8.0
    except Exception:
        pass

    vl = scene.view_layers[0]
    vl.use_pass_normal = True
    vl.use_pass_diffuse_color = True

    vs = scene.view_settings
    vs.view_transform = DEFAULT_RENDER["view_transform"]
    try:
        vs.look = DEFAULT_RENDER["view_look"]
    except Exception:
        pass
    vs.exposure = 0.0
    vs.gamma = 1.0
    scene.display_settings.display_device = "sRGB"
    scene.render.filepath = scene.render.filepath or "//render.png"
    if preview:
        cy.samples = int(DEFAULT_RENDER["preview_samples"])
    return scene


# ---------------------------------------------------------------------------
# 3. Studio presets
# ---------------------------------------------------------------------------

STUDIO_PRESETS = {
    "dark_studio": dict(
        backdrop_hex="#12141a",
        floor_hex="#12141a",
        floor_roughness=0.42,
        wall_roughness=0.50,
        floor_specular=0.0,
        world_hex="#0a0c11",
        world_strength=0.22,
        exposure=0.0,
        key_kelvin=5600,
        rim_kelvin=6500,
        fill_kelvin=4200,
        catchlight_kelvin=5600,
        light_scale=1.0,
        key_energy=58.0,
        rim_energy=46.0,
        fill_energy=9.0,
        top_energy=18.0,
        catchlight_energy=20.0,
        light_distance=0.72,
        key_size=(0.78, 0.56),
        fill_size=(0.82, 0.60),
        rim_size=(0.10, 0.62),
        top_size=(0.55, 0.46),
        catchlight_size=(0.22, 0.13),
        reflection_flags=False,
        backdrop_camera_emission=0.0,
        description=(
            "Deep charcoal-obsidian seamless cyclorama (#12141a) with matte "
            "dark floor (roughness 0.42), soft grounded contact shadows and "
            "crisp dual cool rim lights."
        ),
    ),
    "light_editorial": dict(
        backdrop_hex="#eceef2",
        floor_hex="#eceef2",
        floor_roughness=0.55,
        wall_roughness=0.60,
        floor_specular=0.06,
        world_hex="#e7e9ee",
        world_strength=0.008,
        exposure=-1.0,
        key_kelvin=5600,
        rim_kelvin=6500,
        fill_kelvin=4200,
        catchlight_kelvin=5600,
        light_scale=1.0,
        key_energy=32.0,
        rim_energy=26.0,
        fill_energy=0.8,
        top_energy=1.5,
        catchlight_energy=5.0,
        light_distance=0.75,
        key_size=(0.55, 0.45),
        fill_size=(0.92, 0.70),
        rim_size=(0.10, 0.64),
        top_size=(0.55, 0.45),
        catchlight_size=(0.22, 0.13),
        reflection_flags=True,
        backdrop_camera_emission=1.6,
        description=(
            "Warm neutral off-white cyclorama (#eceef2) inspired by Braun / "
            "Teenage Engineering product photography with soft studio bounce."
        ),
    ),
}


def get_preset(name):
    if name not in STUDIO_PRESETS:
        raise KeyError(f"unknown studio preset '{name}'")
    return STUDIO_PRESETS[name]


# ---------------------------------------------------------------------------
# 4. Seamless cyclorama / shadow-catcher stage
# ---------------------------------------------------------------------------


def _make_backdrop_material(name, hex_color, roughness, specular=0.4, camera_emission=0.0):
    mat = bpy.data.materials.get(name)
    if mat is not None:
        return mat
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    out.location = (520, 0)
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.location = (0, 0)
    bsdf.inputs["Base Color"].default_value = hex_to_linear_rgba(hex_color)
    bsdf.inputs["Metallic"].default_value = 0.0
    bsdf.inputs["Roughness"].default_value = float(roughness)
    for key in ("Specular IOR Level", "Specular"):
        if key in bsdf.inputs:
            bsdf.inputs[key].default_value = float(specular)
            break
    if camera_emission and float(camera_emission) > 0.0:
        lp = nt.nodes.new("ShaderNodeLightPath")
        lp.location = (-420, 220)
        em = nt.nodes.new("ShaderNodeEmission")
        em.location = (0, -260)
        em.inputs["Color"].default_value = hex_to_linear_rgba(hex_color)
        em.inputs["Strength"].default_value = float(camera_emission)
        add = nt.nodes.new("ShaderNodeAddShader")
        add.location = (200, -140)
        mix = nt.nodes.new("ShaderNodeMixShader")
        mix.location = (340, 40)
        nt.links.new(bsdf.outputs[0], add.inputs[0])
        nt.links.new(em.outputs[0], add.inputs[1])
        nt.links.new(lp.outputs["Is Camera Ray"], mix.inputs[0])
        nt.links.new(bsdf.outputs[0], mix.inputs[1])
        nt.links.new(add.outputs[0], mix.inputs[2])
        nt.links.new(mix.outputs[0], out.inputs["Surface"])
    else:
        nt.links.new(bsdf.outputs[0], out.inputs["Surface"])
    return mat


def build_cyclorama(
    scene,
    preset_name,
    transparent=False,
    shadow_catcher=False,
    radius_floor=2.6,
    cove_radius=0.85,
    wall_height=3.0,
    segments=160,
    camera_az_deg=None,
):
    """Build a 360 degree seamless bowl cyclorama (or shadow-catcher plane).

    The circular sweep is camera-direction independent: a flat floor under the
    subject blends through a quarter-round cove into a tall backdrop wall.
    Returns the created object (or None for a pure transparent cutout).
    """
    preset = get_preset(preset_name)
    name_prefix = f"studio_{preset_name}_cyclorama"

    if preset_name == "light_editorial" and not transparent and camera_az_deg is not None:
        return _build_directional_cyclorama(
            scene,
            preset_name,
            camera_az_deg=float(camera_az_deg),
            name_prefix=name_prefix,
        )

    if transparent:
        if not shadow_catcher:
            return None
        # Shadow catcher floor disk
        mesh = bpy.data.meshes.new(name_prefix + "_shadow")
        verts = [(0.0, 0.0, 0.0)]
        n = 96
        for i in range(n):
            a = 2.0 * math.pi * i / n
            verts.append((2.2 * math.cos(a), 2.2 * math.sin(a), 0.0))
        faces = [(0, 1 + i, 1 + (i + 1) % n) for i in range(n)]
        mesh.from_pydata(verts, [], faces)
        mesh.update()
        ob = bpy.data.objects.new(name_prefix + "_shadow", mesh)
        scene.collection.objects.link(ob)
        mat = _make_backdrop_material(
            f"studio_{preset_name}_shadow_mat",
            preset["floor_hex"],
            preset["floor_roughness"],
            preset["floor_specular"],
        )
        mesh.materials.append(mat)
        ob.is_shadow_catcher = True
        return ob

    R0 = float(radius_floor)
    Rc = float(cove_radius)
    H = float(wall_height)

    # radial profile: floor -> cove -> wall
    prof_r = []
    prof_z = []
    floor_steps = 18
    for i in range(floor_steps + 1):
        r = R0 * i / floor_steps
        prof_r.append(r)
        prof_z.append(0.0)
    cove_steps = 26
    for i in range(1, cove_steps + 1):
        t = 0.5 * math.pi * i / cove_steps
        prof_r.append(R0 + Rc * math.sin(t))
        prof_z.append(Rc - Rc * math.cos(t))
    wall_steps = 6
    for i in range(1, wall_steps + 1):
        prof_r.append(R0 + Rc)
        prof_z.append(Rc + (H - Rc) * i / wall_steps)

    nseg = int(segments)
    verts = [(0.0, 0.0, float(prof_z[0]))]
    ring_start = []
    for j in range(1, len(prof_r)):
        ring_start.append(len(verts))
        r = prof_r[j]
        z = prof_z[j]
        for s in range(nseg):
            a = 2.0 * math.pi * s / nseg
            verts.append((r * math.cos(a), r * math.sin(a), z))

    faces_floor = []
    faces_wall = []
    mat_floor_idx = 0
    mat_wall_idx = 1
    # fan at center to first ring
    first = ring_start[0]
    for s in range(nseg):
        faces_floor.append((0, first + s, first + (s + 1) % nseg))
    for j in range(len(ring_start) - 1):
        a0 = ring_start[j]
        a1 = ring_start[j + 1]
        # profile index j+1 is first ring; floor rings end at index floor_steps
        is_floor = (j + 1) <= floor_steps
        for s in range(nseg):
            sn = (s + 1) % nseg
            f = (a0 + s, a1 + s, a1 + sn, a0 + sn)
            if is_floor:
                faces_floor.append(f)
            else:
                faces_wall.append(f)

    faces = faces_floor + faces_wall
    mesh = bpy.data.meshes.new(name_prefix)
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    # assign material indices: floor faces first, wall faces after
    for i, poly in enumerate(mesh.polygons):
        poly.material_index = mat_floor_idx if i < len(faces_floor) else mat_wall_idx
        poly.use_smooth = True
    # fix winding to face inward/upward by recalculating normals
    import bmesh

    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    # recalc can flip; verify a floor face normal points up
    up_ok = False
    for poly in mesh.polygons:
        if poly.material_index == 0 and poly.area > 1e-4:
            if poly.normal.z > 0:
                up_ok = True
            break
    if not up_ok:
        mesh.flip_normals()

    cam_em = float(preset.get("backdrop_camera_emission", 0.0))
    mat_floor = _make_backdrop_material(
        f"studio_{preset_name}_floor",
        preset["floor_hex"],
        preset["floor_roughness"],
        preset["floor_specular"],
        camera_emission=cam_em,
    )
    mat_wall = _make_backdrop_material(
        f"studio_{preset_name}_wall",
        preset["backdrop_hex"],
        preset["wall_roughness"],
        preset["floor_specular"] * 0.35,
        camera_emission=cam_em * 1.02,
    )
    mesh.materials.append(mat_floor)
    mesh.materials.append(mat_wall)
    ob = bpy.data.objects.new(name_prefix, mesh)
    ob["studio_preset"] = preset_name
    scene.collection.objects.link(ob)
    return ob


def _build_directional_cyclorama(scene, preset_name, camera_az_deg, name_prefix):
    """A classic seamless sweep (flat floor -> cove -> back wall) placed on the
    side of the subject opposite the camera, so metals reflect the darker
    room/camera side instead of a white wall behind the lens."""
    preset = get_preset(preset_name)
    back_start = 0.85
    cove_r = 0.55
    wall_h = 3.0
    front = 3.2
    half_w = 3.6

    # profile in local (u, z), u positive toward camera
    us = []
    zs = []
    floor_steps = 18
    for i in range(floor_steps + 1):
        us.append(front + (-back_start - front) * i / floor_steps)
        zs.append(0.0)
    floor_end_idx = len(us) - 1
    cove_steps = 22
    for i in range(1, cove_steps + 1):
        t = 0.5 * math.pi * i / cove_steps
        us.append(-back_start - cove_r * math.sin(t))
        zs.append(cove_r - cove_r * math.cos(t))
    wall_steps = 5
    for i in range(1, wall_steps + 1):
        us.append(-back_start - cove_r)
        zs.append(cove_r + (wall_h - cove_r) * i / wall_steps)

    x_steps = 8
    verts = []
    for j in range(len(us)):
        for i in range(x_steps + 1):
            x = -half_w + 2.0 * half_w * i / x_steps
            verts.append((x, us[j], zs[j]))
    faces_floor = []
    faces_wall = []
    nx = x_steps + 1
    for j in range(len(us) - 1):
        for i in range(x_steps):
            a = j * nx + i
            b = a + 1
            c = a + nx + 1
            d = a + nx
            f = (a, b, c, d)
            if j < floor_end_idx:
                faces_floor.append(f)
            else:
                faces_wall.append(f)
    faces = faces_floor + faces_wall
    mesh = bpy.data.meshes.new(name_prefix)
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    for i, poly in enumerate(mesh.polygons):
        poly.material_index = 0 if i < len(faces_floor) else 1
        poly.use_smooth = True
    cam_em = float(preset.get("backdrop_camera_emission", 0.0))
    mat_floor = _make_backdrop_material(
        f"studio_{preset_name}_floor",
        preset["floor_hex"],
        preset["floor_roughness"],
        preset["floor_specular"],
        camera_emission=cam_em,
    )
    mat_wall = _make_backdrop_material(
        f"studio_{preset_name}_wall",
        preset["backdrop_hex"],
        preset["wall_roughness"],
        preset["floor_specular"] * 0.35,
        camera_emission=cam_em * 1.02,
    )
    mesh.materials.append(mat_floor)
    mesh.materials.append(mat_wall)
    ob = bpy.data.objects.new(name_prefix, mesh)
    scene.collection.objects.link(ob)
    ob.rotation_euler = (0.0, 0.0, -math.radians(camera_az_deg))
    ob["studio_preset"] = preset_name
    return ob


def setup_world(scene, preset_name, transparent=False):
    preset = get_preset(preset_name)
    world = bpy.data.worlds.new(f"studio_{preset_name}_world")
    world.use_nodes = True
    scene.world = world
    nt = world.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputWorld")
    bg = nt.nodes.new("ShaderNodeBackground")
    bg.inputs["Color"].default_value = hex_to_linear_rgba(preset["world_hex"])
    bg.inputs["Strength"].default_value = float(preset["world_strength"])
    nt.links.new(bg.outputs[0], out.inputs["Surface"])
    scene.view_settings.exposure = float(preset["exposure"])
    return world


# ---------------------------------------------------------------------------
# 5. Procedural PBR material library
# ---------------------------------------------------------------------------


def _out(node, names):
    for n in names:
        if n in node.outputs:
            return node.outputs[n]
    return node.outputs[0]


def _set_input(node, names, value):
    for n in names if isinstance(names, (list, tuple)) else [names]:
        if n in node.inputs:
            node.inputs[n].default_value = value
            return True
    return False


def _new_pbr(name):
    mat = bpy.data.materials.get(name)
    if mat is not None:
        bpy.data.materials.remove(mat)
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    out.location = (520, 0)
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.location = (200, 0)
    nt.links.new(bsdf.outputs[0], out.inputs["Surface"])
    return mat, nt, out, bsdf


def _chain_bevel(nt, bsdf, radius_mm):
    if radius_mm is None or radius_mm <= 0.0:
        return None
    bev = nt.nodes.new("ShaderNodeBevel")
    bev.location = (-60, -220)
    bev.inputs["Radius"].default_value = float(radius_mm) * 0.001
    try:
        bev.samples = 2
    except Exception:
        pass
    return bev


def _add_grain_and_bump(
    nt,
    bsdf,
    bevel,
    grain_scale=2200.0,
    roughness=0.3,
    rough_delta=0.03,
    bump_strength=0.05,
    bump_distance_m=0.000012,
    mapping_scale=(1.0, 1.0, 1.0),
):
    tc = nt.nodes.new("ShaderNodeTexCoord")
    tc.location = (-900, -200)
    mapping = nt.nodes.new("ShaderNodeMapping")
    mapping.location = (-720, -200)
    mapping.inputs["Scale"].default_value = mapping_scale
    nt.links.new(tc.outputs["Object"], mapping.inputs["Vector"])
    noise = nt.nodes.new("ShaderNodeTexNoise")
    noise.location = (-520, -200)
    noise.inputs["Scale"].default_value = float(grain_scale)
    noise.inputs["Detail"].default_value = 2.0
    noise.inputs["Roughness"].default_value = 0.55
    noise.inputs["Distortion"].default_value = 0.15
    nt.links.new(mapping.outputs["Vector"], noise.inputs["Vector"])
    fac = _out(noise, ["Factor", "Fac"])

    if rough_delta > 0.0:
        mr = nt.nodes.new("ShaderNodeMapRange")
        mr.location = (-280, 120)
        mr.inputs["From Min"].default_value = 0.30
        mr.inputs["From Max"].default_value = 0.70
        mr.inputs["To Min"].default_value = max(0.0, roughness - rough_delta)
        mr.inputs["To Max"].default_value = min(1.0, roughness + rough_delta)
        nt.links.new(fac, mr.inputs["Value"])
        nt.links.new(mr.outputs["Result"], bsdf.inputs["Roughness"])

    normal_src = bevel.outputs["Normal"] if bevel is not None else None
    if bump_strength > 0.0:
        bump = nt.nodes.new("ShaderNodeBump")
        bump.location = (-280, -220)
        bump.inputs["Strength"].default_value = float(bump_strength)
        bump.inputs["Distance"].default_value = float(bump_distance_m)
        nt.links.new(fac, bump.inputs["Height"])
        if normal_src is not None:
            nt.links.new(normal_src, bump.inputs["Normal"])
        normal_src = bump.outputs["Normal"]
    if normal_src is not None:
        nt.links.new(normal_src, bsdf.inputs["Normal"])


def _make_metal(
    name,
    base_hex,
    metallic,
    roughness,
    bevel_mm=0.25,
    grain_scale=2300.0,
    rough_delta=0.03,
    bump_strength=0.05,
    bump_distance_m=0.000012,
    mapping_scale=(1.0, 1.0, 1.0),
    coat=0.0,
    coat_roughness=0.10,
    anisotropic=0.0,
    anisotropic_rotation=0.0,
    sheen=0.0,
    specular=0.5,
):
    mat, nt, out, bsdf = _new_pbr(name)
    _set_input(bsdf, "Base Color", hex_to_linear_rgba(base_hex))
    _set_input(bsdf, "Metallic", float(metallic))
    _set_input(bsdf, "Roughness", float(roughness))
    _set_input(bsdf, "Specular IOR Level", float(specular))
    if coat > 0.0:
        _set_input(bsdf, "Coat Weight", float(coat))
        _set_input(bsdf, "Coat Roughness", float(coat_roughness))
    if anisotropic > 0.0:
        _set_input(bsdf, "Anisotropic", float(anisotropic))
        _set_input(bsdf, "Anisotropic Rotation", float(anisotropic_rotation))
    if sheen > 0.0:
        _set_input(bsdf, "Sheen Weight", float(sheen))
        _set_input(bsdf, "Sheen Roughness", 0.45)
    bevel = _chain_bevel(nt, bsdf, bevel_mm)
    _add_grain_and_bump(
        nt,
        bsdf,
        bevel,
        grain_scale=grain_scale,
        roughness=roughness,
        rough_delta=rough_delta,
        bump_strength=bump_strength,
        bump_distance_m=bump_distance_m,
        mapping_scale=mapping_scale,
    )
    return mat


def _make_carbon():
    mat, nt, out, bsdf = _new_pbr("carbon_2x2_twill")
    _set_input(bsdf, "Base Color", hex_to_linear_rgba("#1a1d22"))
    _set_input(bsdf, "Metallic", 0.15)
    _set_input(bsdf, "Roughness", 0.30)
    _set_input(bsdf, "Specular IOR Level", 0.55)
    _set_input(bsdf, "Anisotropic", 0.35)
    _set_input(bsdf, "Coat Weight", 0.25)
    _set_input(bsdf, "Coat Roughness", 0.06)
    bevel = _chain_bevel(nt, bsdf, 0.22)

    tc = nt.nodes.new("ShaderNodeTexCoord")
    tc.location = (-1100, -120)
    mapping = nt.nodes.new("ShaderNodeMapping")
    mapping.location = (-940, -120)
    mapping.inputs["Scale"].default_value = (130.0, 130.0, 130.0)
    nt.links.new(tc.outputs["Object"], mapping.inputs["Vector"])

    wave_x = nt.nodes.new("ShaderNodeTexWave")
    wave_x.location = (-740, 40)
    wave_x.wave_type = "BANDS"
    wave_x.bands_direction = "X"
    wave_x.wave_profile = "SIN"
    wave_x.inputs["Scale"].default_value = 1.6
    wave_x.inputs["Distortion"].default_value = 0.0
    wave_x.inputs["Detail"].default_value = 0.0
    nt.links.new(mapping.outputs["Vector"], wave_x.inputs["Vector"])

    wave_y = nt.nodes.new("ShaderNodeTexWave")
    wave_y.location = (-740, -200)
    wave_y.wave_type = "BANDS"
    wave_y.bands_direction = "Y"
    wave_y.wave_profile = "SIN"
    wave_y.inputs["Scale"].default_value = 1.6
    wave_y.inputs["Distortion"].default_value = 0.0
    wave_y.inputs["Detail"].default_value = 0.0
    nt.links.new(mapping.outputs["Vector"], wave_y.inputs["Vector"])

    checker = nt.nodes.new("ShaderNodeTexChecker")
    checker.location = (-740, -440)
    checker.inputs["Scale"].default_value = 2.2
    nt.links.new(mapping.outputs["Vector"], checker.inputs["Vector"])
    chk = _out(checker, ["Factor", "Fac"])

    # warp or weft selection: mix = wx*chk + wy*(1-chk)
    inv = nt.nodes.new("ShaderNodeMath")
    inv.operation = "SUBTRACT"
    inv.location = (-520, -420)
    inv.inputs[0].default_value = 1.0
    nt.links.new(chk, inv.inputs[1])
    mx = nt.nodes.new("ShaderNodeMath")
    mx.operation = "MULTIPLY"
    mx.location = (-420, 40)
    nt.links.new(_out(wave_x, ["Factor", "Fac"]), mx.inputs[0])
    nt.links.new(chk, mx.inputs[1])
    my = nt.nodes.new("ShaderNodeMath")
    my.operation = "MULTIPLY"
    my.location = (-420, -200)
    nt.links.new(_out(wave_y, ["Factor", "Fac"]), my.inputs[0])
    nt.links.new(inv.outputs[0], my.inputs[1])
    add = nt.nodes.new("ShaderNodeMath")
    add.operation = "ADD"
    add.location = (-240, -60)
    nt.links.new(mx.outputs[0], add.inputs[0])
    nt.links.new(my.outputs[0], add.inputs[1])

    mr = nt.nodes.new("ShaderNodeMapRange")
    mr.location = (-60, 140)
    mr.inputs["From Min"].default_value = 0.05
    mr.inputs["From Max"].default_value = 1.05
    mr.inputs["To Min"].default_value = 0.22
    mr.inputs["To Max"].default_value = 0.38
    nt.links.new(add.outputs[0], mr.inputs["Value"])
    nt.links.new(mr.outputs["Result"], bsdf.inputs["Roughness"])

    bump = nt.nodes.new("ShaderNodeBump")
    bump.location = (-40, -260)
    bump.inputs["Strength"].default_value = 0.16
    bump.inputs["Distance"].default_value = 0.00008
    nt.links.new(add.outputs[0], bump.inputs["Height"])
    if bevel is not None:
        nt.links.new(bevel.outputs["Normal"], bump.inputs["Normal"])
    nt.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
    # subtle micro grain overlay on the weave
    return mat


def _make_glass(name, base_hex, transmission, ior, roughness, absorption_density=None):
    mat, nt, out, bsdf = _new_pbr(name)
    _set_input(bsdf, "Base Color", hex_to_linear_rgba(base_hex))
    _set_input(bsdf, "Metallic", 0.0)
    _set_input(bsdf, "Roughness", float(roughness))
    _set_input(bsdf, "IOR", float(ior))
    _set_input(bsdf, "Transmission Weight", float(transmission))
    _set_input(bsdf, "Specular IOR Level", 0.5)
    bevel = _chain_bevel(nt, bsdf, 0.15)
    if bevel is not None:
        nt.links.new(bevel.outputs["Normal"], bsdf.inputs["Normal"])
    if absorption_density:
        vol = nt.nodes.new("ShaderNodeVolumeAbsorption")
        vol.location = (200, -320)
        vol.inputs["Color"].default_value = hex_to_linear_rgba(base_hex)
        vol.inputs["Density"].default_value = float(absorption_density)
        nt.links.new(vol.outputs["Volume"], out.inputs["Volume"])
    return mat


def build_material_library():
    """Create the shared 14-material procedural PBR library.

    Returns dict material_key -> bpy.types.Material. Every material carries a
    ShaderNodeBevel micro-bevel of 0.15 to 0.35 mm so machined edges catch
    specular highlights without altering CAD geometry.
    """
    lib = {}

    # 1. al_7075_satin - bead-blasted satin silver aluminium
    lib["al_7075_satin"] = _make_metal(
        "al_7075_satin",
        "#cfd4dc",
        metallic=0.95,
        roughness=0.26,
        bevel_mm=0.28,
        grain_scale=2600.0,
        rough_delta=0.035,
        bump_strength=0.06,
        bump_distance_m=0.000014,
        coat=0.03,
    )

    # 2. ss_316l_machined - brushed stainless steel, stretched anisotropic grain
    lib["ss_316l_machined"] = _make_metal(
        "ss_316l_machined",
        "#c4c9cf",
        metallic=0.98,
        roughness=0.20,
        bevel_mm=0.22,
        grain_scale=420.0,
        rough_delta=0.035,
        bump_strength=0.05,
        bump_distance_m=0.000012,
        mapping_scale=(0.045, 1.0, 1.0),
        anisotropic=0.55,
        anisotropic_rotation=0.0,
    )

    # 3. steel_17_4ph_polished - hardened chrome / 17-4PH pins, shafts, screws
    lib["steel_17_4ph_polished"] = _make_metal(
        "steel_17_4ph_polished",
        "#e2e6ec",
        metallic=1.0,
        roughness=0.10,
        bevel_mm=0.15,
        grain_scale=3200.0,
        rough_delta=0.015,
        bump_strength=0.02,
        bump_distance_m=0.000006,
        coat=0.05,
    )

    # 4. anodized_dark_slate
    lib["anodized_dark_slate"] = _make_metal(
        "anodized_dark_slate",
        "#262a33",
        metallic=0.88,
        roughness=0.34,
        bevel_mm=0.22,
        grain_scale=2200.0,
        rough_delta=0.04,
        bump_strength=0.06,
        bump_distance_m=0.000018,
    )

    # 5. anodized_cobalt
    lib["anodized_cobalt"] = _make_metal(
        "anodized_cobalt",
        "#1d63dc",
        metallic=0.88,
        roughness=0.28,
        bevel_mm=0.22,
        grain_scale=2200.0,
        rough_delta=0.035,
        bump_strength=0.05,
        bump_distance_m=0.000014,
        coat=0.04,
    )

    # 6. anodized_signal_orange
    lib["anodized_signal_orange"] = _make_metal(
        "anodized_signal_orange",
        "#e85a1c",
        metallic=0.85,
        roughness=0.26,
        bevel_mm=0.22,
        grain_scale=2200.0,
        rough_delta=0.03,
        bump_strength=0.05,
        bump_distance_m=0.000014,
        coat=0.04,
    )

    # 7. anodized_crimson
    lib["anodized_crimson"] = _make_metal(
        "anodized_crimson",
        "#c82333",
        metallic=0.88,
        roughness=0.26,
        bevel_mm=0.22,
        grain_scale=2200.0,
        rough_delta=0.03,
        bump_strength=0.05,
        bump_distance_m=0.000014,
        coat=0.04,
    )

    # 8. anodized_teal
    lib["anodized_teal"] = _make_metal(
        "anodized_teal",
        "#0fa3b1",
        metallic=0.88,
        roughness=0.28,
        bevel_mm=0.22,
        grain_scale=2200.0,
        rough_delta=0.035,
        bump_strength=0.05,
        bump_distance_m=0.000014,
        coat=0.04,
    )

    # 9. brass_c360 - machined satin brass/gold
    lib["brass_c360"] = _make_metal(
        "brass_c360",
        "#d4a23a",
        metallic=0.98,
        roughness=0.22,
        bevel_mm=0.22,
        grain_scale=2800.0,
        rough_delta=0.03,
        bump_strength=0.045,
        bump_distance_m=0.000012,
        coat=0.05,
    )

    # 10. copper_winding
    lib["copper_winding"] = _make_metal(
        "copper_winding",
        "#b85d2e",
        metallic=0.98,
        roughness=0.20,
        bevel_mm=0.18,
        grain_scale=1800.0,
        rough_delta=0.035,
        bump_strength=0.05,
        bump_distance_m=0.000012,
        coat=0.04,
    )

    # 11. carbon_2x2_twill
    lib["carbon_2x2_twill"] = _make_carbon()

    # 12. silicone_charcoal
    lib["silicone_charcoal"] = _make_metal(
        "silicone_charcoal",
        "#1e2128",
        metallic=0.0,
        roughness=0.78,
        bevel_mm=0.30,
        grain_scale=1400.0,
        rough_delta=0.04,
        bump_strength=0.10,
        bump_distance_m=0.00005,
        sheen=0.25,
        specular=0.42,
    )

    # 13. fluid_sapphire_glass
    lib["fluid_sapphire_glass"] = _make_glass(
        "fluid_sapphire_glass",
        "#1ca3ec",
        transmission=0.88,
        ior=1.333,
        roughness=0.05,
        absorption_density=28.0,
    )

    # 14. acrylic_clear_lid
    lib["acrylic_clear_lid"] = _make_glass(
        "acrylic_clear_lid",
        "#f5f8fc",
        transmission=0.94,
        ior=1.49,
        roughness=0.03,
        absorption_density=None,
    )

    return lib


def assign_material(obj, material):
    mesh = obj.data
    if mesh is None:
        return
    mesh.materials.clear()
    mesh.materials.append(material)


# ---------------------------------------------------------------------------
# 6. 3-point + dual rim lighting rig
# ---------------------------------------------------------------------------


def _add_area_light(
    scene,
    name,
    location,
    target,
    energy,
    kelvin,
    size,
    distance_scale=1.0,
):
    data = bpy.data.lights.new(name, "AREA")
    data.shape = "RECTANGLE"
    data.size = float(size[0]) * float(distance_scale)
    data.size_y = float(size[1]) * float(distance_scale)
    data.energy = float(energy) * (distance_scale**2)
    data.color = kelvin_to_linear_rgb(kelvin)
    ob = bpy.data.objects.new(name, data)
    scene.collection.objects.link(ob)
    ob.location = Vector(location)
    ob.rotation_euler = (
        (Vector(target) - Vector(location)).to_track_quat("-Z", "Y").to_euler()
    )
    return ob


def setup_light_rig(
    scene,
    preset_name,
    cam,
    target,
    subject_radius,
    macro=False,
    rig_scale=1.0,
):
    """Place a camera-relative 3-point + dual rim studio rig.

    Wraps the subject with a large 5600 K key softbox, cool 6500 K rim strips,
    warm 4200 K fill, overhead top softbox and an optional low-angle 5600 K
    macro catchlight (for internal threads, gears and channels).
    """
    preset = get_preset(preset_name)
    # remove existing studio lights / flags for deterministic re-rigging
    for ob in list(scene.objects):
        if (ob.type == "LIGHT" and ob.name.startswith("studio_")) or ob.name.startswith("studio_flag_"):
            bpy.data.objects.remove(ob, do_unlink=True)

    q = cam.matrix_world.to_quaternion()
    right = q @ Vector((1.0, 0.0, 0.0))
    up = q @ Vector((0.0, 1.0, 0.0))
    front = q @ Vector((0.0, 0.0, 1.0))  # from target toward camera
    tgt = Vector(target)

    # Distance L scales gently with subject size, clamped for studio consistency
    L = max(0.52, min(2.4, 5.2 * float(subject_radius))) * float(rig_scale)
    # base preset energies are calibrated at L = 0.72 m
    dscale = L / 0.72
    kscale = preset["light_scale"]

    def P(fr, rt, uu):
        return tgt + front * (fr * L) + right * (rt * L) + up * (uu * L)

    lights = []
    # Large soft overhead key (5600 K) from camera-left, above
    lights.append(
        _add_area_light(
            scene,
            "studio_key",
            P(0.78, -0.58, 0.82),
            tgt + up * (0.05 * L),
            preset["key_energy"] * kscale,
            preset["key_kelvin"],
            preset["key_size"],
            dscale,
        )
    )
    # Overhead top softbox
    lights.append(
        _add_area_light(
            scene,
            "studio_top",
            P(0.05, 0.08, 1.45),
            tgt,
            preset["top_energy"] * kscale,
            preset["key_kelvin"],
            preset["top_size"],
            dscale,
        )
    )
    # Subtle warm fill (4200 K) lifting shadow pockets from camera-right/low
    lights.append(
        _add_area_light(
            scene,
            "studio_fill",
            P(0.72, 0.92, 0.24),
            tgt,
            preset["fill_energy"] * kscale,
            preset["fill_kelvin"],
            preset["fill_size"],
            dscale,
        )
    )
    # Cool dual rim strips (6500 K) carving the silhouette
    lights.append(
        _add_area_light(
            scene,
            "studio_rim_left",
            P(-0.86, -0.78, 0.60),
            tgt + up * (0.06 * L),
            preset["rim_energy"] * kscale,
            preset["rim_kelvin"],
            preset["rim_size"],
            dscale,
        )
    )
    lights.append(
        _add_area_light(
            scene,
            "studio_rim_right",
            P(-0.82, 0.74, 0.48),
            tgt + up * (0.04 * L),
            preset["rim_energy"] * 0.88 * kscale,
            preset["rim_kelvin"],
            preset["rim_size"],
            dscale,
        )
    )
    # Dark negative-fill reflection flags (glossy-ray only, invisible to camera)
    if preset.get("reflection_flags"):
        flag_mat = bpy.data.materials.get("studio_reflection_flag_mat")
        if flag_mat is None:
            flag_mat = bpy.data.materials.new("studio_reflection_flag_mat")
            flag_mat.use_nodes = True
            nt = flag_mat.node_tree
            nt.nodes.clear()
            out = nt.nodes.new("ShaderNodeOutputMaterial")
            bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
            bsdf.inputs["Base Color"].default_value = hex_to_linear_rgba("#17191f")
            bsdf.inputs["Roughness"].default_value = 0.82
            bsdf.inputs["Metallic"].default_value = 0.0
            nt.links.new(bsdf.outputs[0], out.inputs["Surface"])
        dcam_L = (Vector(cam.location) - tgt).length / max(L, 1e-6)
        for tag, fr, rt, uu, sx, sy in (
            ("left", 0.62, -1.18, 0.38, 0.85, 1.35),
            ("right", 0.62, 1.12, 0.30, 0.75, 1.25),
            ("top", 0.10, 0.05, 1.65, 1.10, 0.70),
            ("cam_back", dcam_L + 0.55, 0.0, 0.42, 2.6, 2.6),
        ):
            loc = P(fr, rt, uu)
            w = sx * L
            h = sy * L
            verts = [(-w * 0.5, -h * 0.5, 0.0), (w * 0.5, -h * 0.5, 0.0), (w * 0.5, h * 0.5, 0.0), (-w * 0.5, h * 0.5, 0.0)]
            me = bpy.data.meshes.new(f"studio_flag_{tag}")
            me.from_pydata(verts, [], [(0, 1, 2, 3)])
            me.update()
            me.materials.append(flag_mat)
            ob = bpy.data.objects.new(f"studio_flag_{tag}", me)
            scene.collection.objects.link(ob)
            ob.location = loc
            ob.rotation_euler = (tgt - loc).to_track_quat("Z", "Y").to_euler()
            ob.visible_camera = False
            ob.visible_diffuse = False
            ob.visible_shadow = False
            ob.visible_transmission = False
            ob.visible_glossy = True
            lights.append(ob)

    # Low-angle macro specular catchlight toggle
    if macro:
        lights.append(
            _add_area_light(
                scene,
                "studio_catchlight",
                P(0.42, 0.22, 0.02),
                tgt - up * (0.02 * L),
                preset["catchlight_energy"] * kscale,
                preset["catchlight_kelvin"],
                preset["catchlight_size"],
                dscale,
            )
        )
    return lights


# ---------------------------------------------------------------------------
# 7. Auto-framing camera helpers
# ---------------------------------------------------------------------------


def _world_points_from_objects(objs):
    pts = []
    for ob in objs:
        if ob is None or ob.type != "MESH":
            continue
        mw = ob.matrix_world
        bb = ob.bound_box
        for corner in bb:
            pts.append(mw @ Vector(corner))
    return pts


def _world_points_from_vertices(objs, step=1):
    pts = []
    for ob in objs:
        if ob is None or ob.type != "MESH":
            continue
        mw = ob.matrix_world
        verts = ob.data.vertices
        for i in range(0, len(verts), step):
            pts.append(mw @ verts[i].co)
    return pts


def world_bbox(objs):
    bpy.context.view_layer.update()
    pts = _world_points_from_objects(objs)
    if not pts:
        return Vector((0, 0, 0)), Vector((0, 0, 0))
    xs = [p.x for p in pts]
    ys = [p.y for p in pts]
    zs = [p.z for p in pts]
    return Vector((min(xs), min(ys), min(zs))), Vector((max(xs), max(ys), max(zs)))


def make_camera(scene, name="StudioCam"):
    cam_data = bpy.data.cameras.new(name)
    cam_data.sensor_width = 36.0
    cam_data.sensor_fit = "HORIZONTAL"
    cam_data.clip_start = 0.005
    cam_data.clip_end = 60.0
    cam_data.dof.use_dof = False
    cam = bpy.data.objects.new(name, cam_data)
    scene.collection.objects.link(cam)
    scene.camera = cam
    cam.rotation_mode = "QUATERNION"
    return cam


def auto_frame_camera(
    scene,
    cam,
    objs,
    az_deg,
    el_deg,
    lens=50.0,
    res=(2400, 1800),
    fill_height=0.78,
    fill_width=0.88,
    ortho=False,
    ortho_scale=None,
    dof_fstop=None,
    dof_focus_objs=None,
    dof_focus_point=None,
    roll_deg=0.0,
    use_vertices=False,
):
    """Aim and frame the camera so `objs` fill 74-80% of viewport height.

    Perspective mode solves the exact pinhole projection distance and recentres
    the projected bounding box. Orthographic mode sets an exact ortho_scale.
    """
    if not objs:
        raise ValueError("auto_frame_camera needs at least one mesh object")
    bpy.context.view_layer.update()
    pts = (
        _world_points_from_vertices(objs, step=6)
        if use_vertices
        else _world_points_from_objects(objs)
    )
    if not pts:
        raise ValueError("no world points from objects")

    dirv = direction_from_angles(az_deg, el_deg).normalized()
    # camera orientation: local -Z looks along -dirv
    quat = (-dirv).to_track_quat("-Z", "Y")
    if abs(roll_deg) > 1e-6:
        quat = quat @ Matrix.Rotation(math.radians(roll_deg), 4, "Z").to_quaternion()
    right = quat @ Vector((1, 0, 0))
    up = quat @ Vector((0, 1, 0))

    xs = [p.x for p in pts]
    ys = [p.y for p in pts]
    zs = [p.z for p in pts]
    target = Vector(
        (
            0.5 * (min(xs) + max(xs)),
            0.5 * (min(ys) + max(ys)),
            0.5 * (min(zs) + max(zs)),
        )
    )

    res_x, res_y = float(res[0]), float(res[1])
    aspect = res_x / res_y
    if not ortho:
        cam.data.type = "PERSP"
        cam.data.lens = float(lens)
        cam.data.sensor_width = 36.0
        cam.data.sensor_fit = "HORIZONTAL"
        tan_h = 18.0 / float(lens)
        tan_v = tan_h / aspect  # wait: res_y/res_x -> if landscape tan_v < tan_h
        # Correct vertical half-tangent: tan_v = tan_h * (res_y / res_x)
        tan_v = tan_h * (res_y / res_x)
        fh = max(0.05, min(0.98, fill_height))
        fw = max(0.05, min(0.98, fill_width))
        def _fit_distance(tgt):
            D_need = 0.05
            for p in pts:
                rel = p - tgt
                x = rel.dot(right)
                y = rel.dot(up)
                z = rel.dot(dirv)
                D_need = max(
                    D_need,
                    z + abs(x) / (fw * tan_h),
                    z + abs(y) / (fh * tan_v),
                )
            return D_need

        for _ in range(24):
            D = _fit_distance(target)
            umin = vmin = 1e9
            umax = vmax = -1e9
            zmin = zmax = 0.0
            for p in pts:
                rel = p - target
                x = rel.dot(right)
                y = rel.dot(up)
                z = rel.dot(dirv)
                den = max(D - z, 1e-4)
                u = x / (den * tan_h)
                v = y / (den * tan_v)
                umin = min(umin, u)
                umax = max(umax, u)
                vmin = min(vmin, v)
                vmax = max(vmax, v)
                zmin = min(zmin, z)
                zmax = max(zmax, z)
            uc = 0.5 * (umin + umax)
            vc = 0.5 * (vmin + vmax)
            if max(abs(uc), abs(vc)) < 2e-4:
                break
            depth = max(D - 0.5 * (zmin + zmax), 0.04)
            target = target + right * (uc * depth * tan_h) + up * (vc * depth * tan_v)
        D = _fit_distance(target)
        D *= 1.012
        cam.location = target + dirv * D
        cam.rotation_quaternion = quat
        cam.data.dof.use_dof = bool(dof_fstop)
        if dof_fstop:
            cam.data.dof.aperture_fstop = float(dof_fstop)
            cam.data.dof.aperture_blades = 9
            if dof_focus_point is not None:
                fp = Vector(dof_focus_point)
            elif dof_focus_objs:
                fp, fp2 = world_bbox(dof_focus_objs)
                fp = 0.5 * (fp + fp2)
            else:
                fp = target
            cam.data.dof.focus_distance = max(0.01, (fp - cam.location).dot(-dirv))
        info = {
            "type": "PERSP",
            "lens_mm": float(lens),
            "az_deg": float(az_deg),
            "el_deg": float(el_deg),
            "distance_m": float(D),
            "fstop": float(dof_fstop) if dof_fstop else None,
            "target_m": [round(v, 5) for v in target],
            "location_m": [round(v, 5) for v in cam.location],
            "fill_height": float(fill_height),
            "fill_width": float(fill_width),
        }
    else:
        cam.data.type = "ORTHO"
        minx = min((p - target).dot(right) for p in pts)
        maxx = max((p - target).dot(right) for p in pts)
        miny = min((p - target).dot(up) for p in pts)
        maxy = max((p - target).dot(up) for p in pts)
        target = target + right * (0.5 * (minx + maxx)) + up * (0.5 * (miny + maxy))
        sx = maxx - minx
        sy = maxy - miny
        fh = max(0.05, min(0.98, fill_height))
        fw = max(0.05, min(0.98, fill_width))
        scale_w = sx / fw
        scale_h = sy * (res_x / res_y) / fh
        os_ = max(scale_w, scale_h)
        if ortho_scale is not None:
            os_ = (
                max(float(ortho_scale), os_ * 0.0 + os_)
                if False
                else max(float(ortho_scale), 0.0)
            )
        cam.data.ortho_scale = float(os_)
        D = 2.5
        cam.location = target + dirv * D
        cam.rotation_quaternion = quat
        cam.data.dof.use_dof = False
        info = {
            "type": "ORTHO",
            "ortho_scale_m": float(os_),
            "az_deg": float(az_deg),
            "el_deg": float(el_deg),
            "distance_m": float(D),
            "target_m": [round(v, 5) for v in target],
            "location_m": [round(v, 5) for v in cam.location],
            "fill_height": float(fill_height),
            "fill_width": float(fill_width),
        }

    # store on camera for manifest
    cam["studio_frame_info"] = json.dumps(info)
    bpy.context.view_layer.update()
    return info


def camera_distance_from_azel(az_deg, el_deg):
    return direction_from_angles(az_deg, el_deg)


# ---------------------------------------------------------------------------
# 8. GLB reader / Blender object helpers
# ---------------------------------------------------------------------------


def read_glb_meshes(path):
    """Read a binary glTF's mesh nodes as raw CAD-space (mm) triangle meshes.

    Returns dict node_name -> {"verts_mm": (N,3) float64, "tris": (M,3) int32,
    "material": str}. The GLB root scale/rotation is intentionally ignored so
    vertices stay in SolidCraft millimetres and CAD Z-up coordinates (all studio
    helpers convert to metres).
    """
    data = Path(path).read_bytes()
    magic, version, length = struct.unpack("<4sII", data[:12])
    if magic != b"glTF" or version != 2:
        raise ValueError(f"not a binary glTF 2 file: {path}")
    off = 12
    gltf = None
    binary = None
    while off < length:
        clen, ctype = struct.unpack("<I4s", data[off : off + 8])
        chunk = data[off + 8 : off + 8 + clen]
        if ctype == b"JSON":
            gltf = json.loads(chunk)
        elif ctype == b"BIN\x00":
            binary = chunk
        off += 8 + clen + ((4 - clen % 4) % 4 if clen % 4 else 0)
    if gltf is None or binary is None:
        raise ValueError(f"missing JSON/BIN chunk in {path}")

    comps = {
        5120: ("i1", 1),
        5121: ("u1", 1),
        5122: ("<i2", 2),
        5123: ("<u2", 2),
        5125: ("<u4", 4),
        5126: ("<f4", 4),
    }
    ncomp = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}

    def accessor(idx):
        acc = gltf["accessors"][idx]
        bv = gltf["bufferViews"][acc["bufferView"]]
        dtype, _ = comps[acc["componentType"]]
        n = ncomp[acc["type"]]
        start = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
        arr = np.frombuffer(binary, dtype=dtype, count=acc["count"] * n, offset=start)
        return arr.reshape(acc["count"], n) if n > 1 else arr

    mats = [m.get("name", f"mat{i}") for i, m in enumerate(gltf.get("materials", []))]
    out = {}
    for node in gltf.get("nodes", []):
        if "mesh" not in node:
            continue
        mesh = gltf["meshes"][node["mesh"]]
        if not mesh.get("primitives"):
            continue
        prim = mesh["primitives"][0]
        V = accessor(prim["attributes"]["POSITION"]).astype(np.float64)
        T = accessor(prim["indices"]).astype(np.int64).reshape(-1, 3)
        mat = mats[prim["material"]] if "material" in prim else mats[0]
        out[node["name"]] = {"verts_mm": V, "tris": T, "material": mat}
    return out


def welded_components(verts, faces, tol=1e-4):
    q = np.round(verts / tol).astype(np.int64)
    uniq, inv = np.unique(q, axis=0, return_inverse=True)
    n = len(uniq)
    par = np.arange(n)
    wf = inv[faces]

    def find(x):
        while par[x] != x:
            par[x] = par[par[x]]
            x = par[x]
        return x

    for a, b, c in wf:
        ra, rb, rc = find(a), find(b), find(c)
        par[rb] = ra
        par[rc] = ra
    roots = np.array([find(i) for i in range(n)])
    group = roots[wf[:, 0]]
    return [faces[group == g] for g in sorted(set(group.tolist()))]


def cylinder_fit(verts, comp_faces):
    tris = verts[comp_faces]
    pts = np.unique(np.round(tris.reshape(-1, 3), 6), axis=0)
    c = pts.mean(0)
    _, _, Vt = np.linalg.svd(pts - c, full_matrices=False)
    axis = Vt[0]
    if axis[int(np.argmax(np.abs(axis)))] < 0:
        axis = -axis
    return {"centroid": c, "faces": comp_faces}


def make_mesh_object(
    scene,
    name,
    verts_m,
    tris,
    material=None,
    smooth_angle_deg=34.0,
):
    me = bpy.data.meshes.new(name)
    me.from_pydata(np.asarray(verts_m).tolist(), [], np.asarray(tris).tolist())
    me.validate(verbose=False)
    me.update()
    if material is not None:
        me.materials.append(material)
    me.polygons.foreach_set("use_smooth", [True] * len(me.polygons))
    me.update()
    if smooth_angle_deg is not None and hasattr(me, "set_sharp_from_angle"):
        try:
            me.set_sharp_from_angle(angle=math.radians(float(smooth_angle_deg)))
        except Exception:
            pass
    ob = bpy.data.objects.new(name, me)
    scene.collection.objects.link(ob)
    return ob


def load_glb_bodies(
    scene,
    glb_path,
    materials_by_name,
    only_bodies=None,
    split_pins=True,
    pin_suffixes=("_pins", "pins"),
    material_lookup=None,
    name_prefix="",
):
    """Create Blender mesh objects for every body in a SolidCraft GLB.

    Parameters
    ----------
    materials_by_name : dict pbr-key -> Material
    only_bodies : optional iterable of CAD body names to keep
    material_lookup : callable(body_name) -> pbr-key or None
    Returns list of created objects; each object carries custom properties
    revc_body (original body name), revc_kind ("body" or "pin"), revc_pin_index.
    """
    data = read_glb_meshes(glb_path)
    objs = []
    keep = set(only_bodies) if only_bodies is not None else None
    for body, md in data.items():
        if keep is not None and body not in keep:
            continue
        mat_key = material_lookup(body) if material_lookup else None
        mat = materials_by_name.get(mat_key) if mat_key else None
        V = md["verts_mm"] * 0.001
        T = md["tris"]
        is_pin_group = body.endswith(pin_suffixes)
        if split_pins and is_pin_group:
            comps = [cylinder_fit(V, c) for c in welded_components(V, T)]
            comps.sort(
                key=lambda c: (
                    round(float(c["centroid"][0]), 2),
                    round(float(c["centroid"][1]), 2),
                    round(float(c["centroid"][2]), 2),
                )
            )
            for j, c in enumerate(comps):
                faces = c["faces"]
                vid = np.unique(faces.reshape(-1))
                remap = -np.ones(len(V), dtype=np.int64)
                remap[vid] = np.arange(len(vid))
                subV = V[vid]
                subT = remap[faces]
                nm = f"{name_prefix}{body}__pin{j:02d}"
                ob = make_mesh_object(scene, nm, subV, subT, mat)
                ob["revc_body"] = body
                ob["revc_kind"] = "pin"
                ob["revc_pin_index"] = j
                ob["cad_material"] = md["material"]
                objs.append(ob)
        else:
            nm = f"{name_prefix}{body}"
            ob = make_mesh_object(scene, nm, V, T, mat)
            ob["revc_body"] = body
            ob["revc_kind"] = "body"
            ob["cad_material"] = md["material"]
            objs.append(ob)
    return objs


# ---------------------------------------------------------------------------
# 9. Output helpers (PNG + WebP q90)
# ---------------------------------------------------------------------------


def find_cwebp():
    exe = shutil.which("cwebp")
    if exe:
        return exe
    for cand in ("/opt/homebrew/bin/cwebp", "/usr/local/bin/cwebp"):
        if os.path.exists(cand):
            return cand
    return None


def png_to_webp(png_path, webp_path=None, quality=90):
    png_path = Path(png_path)
    if webp_path is None:
        webp_path = png_path.with_suffix(".webp")
    webp_path = Path(webp_path)
    webp_path.parent.mkdir(parents=True, exist_ok=True)
    exe = find_cwebp()
    if exe:
        cmd = [
            exe,
            "-quiet",
            "-q",
            str(int(quality)),
            str(png_path),
            "-o",
            str(webp_path),
        ]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            raise RuntimeError(f"cwebp failed: {r.stderr[-400:]}")
    else:
        # fallback via system python3 with Pillow
        py = shutil.which("python3") or "python3"
        code = (
            "from PIL import Image; import sys; "
            "im=Image.open(sys.argv[1]); im.save(sys.argv[2], 'WEBP', quality=int(sys.argv[3]))"
        )
        r = subprocess.run(
            [py, "-c", code, str(png_path), str(webp_path), str(int(quality))],
            capture_output=True,
            text=True,
        )
        if r.returncode != 0:
            raise RuntimeError(f"PIL WebP conversion failed: {r.stderr[-400:]}")
    return webp_path


def render_still(
    scene,
    png_path,
    res=(2400, 1800),
    webp=True,
    webp_quality=90,
    transparent=False,
):
    png_path = Path(png_path)
    png_path.parent.mkdir(parents=True, exist_ok=True)
    scene.render.resolution_x = int(res[0])
    scene.render.resolution_y = int(res[1])
    scene.render.resolution_percentage = 100
    scene.render.film_transparent = bool(transparent)
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA" if transparent else "RGB"
    scene.render.image_settings.color_depth = "8"
    scene.render.image_settings.compression = 15
    scene.render.filepath = str(png_path)
    bpy.ops.render.render(write_still=True)
    out = [str(png_path)]
    if webp:
        wpath = png_to_webp(
            png_path, png_path.with_suffix(".webp"), quality=webp_quality
        )
        out.append(str(wpath))
    return out


def new_scene():
    """Reset Blender to an empty scene and return it."""
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0
    return scene


def add_guide_line(scene, name, p0, p1, radius=0.00035, material=None):
    p0 = Vector(p0)
    p1 = Vector(p1)
    cu = bpy.data.curves.new(name, "CURVE")
    cu.dimensions = "3D"
    cu.resolution_u = 1
    cu.bevel_depth = float(radius)
    cu.bevel_resolution = 1
    cu.use_fill_caps = True
    sp = cu.splines.new("POLY")
    sp.points.add(1)
    sp.points[0].co = (p0.x, p0.y, p0.z, 1.0)
    sp.points[1].co = (p1.x, p1.y, p1.z, 1.0)
    ob = bpy.data.objects.new(name, cu)
    if material is not None:
        cu.materials.append(material)
    scene.collection.objects.link(ob)
    return ob


# ---------------------------------------------------------------------------
# CLI self-test: render the 14-material swatch sphere grid (preview quality)
# ---------------------------------------------------------------------------


def _selftest(out_path, samples=32, res=(1200, 600)):
    scene = new_scene()
    configure_cycles(scene, samples=samples, preview=False, res=res)
    setup_world(scene, "dark_studio")
    build_cyclorama(scene, "dark_studio")
    lib = build_material_library()
    names = list(lib.keys())
    cols = 7
    rows = 2
    spacing = 0.075
    objs = []
    for i, nm in enumerate(names):
        cx = (i % cols - (cols - 1) / 2.0) * spacing
        cy = (i // cols - (rows - 1) / 2.0) * spacing
        bpy.ops.mesh.primitive_uv_sphere_add(
            segments=48,
            ring_count=24,
            radius=0.026,
            location=(cx, cy, 0.028),
        )
        ob = bpy.context.active_object
        ob.name = f"swatch_{nm}"
        for p in ob.data.polygons:
            p.use_smooth = True
        assign_material(ob, lib[nm])
        objs.append(ob)
    cam = make_camera(scene)
    auto_frame_camera(
        scene,
        cam,
        objs,
        az_deg=-12,
        el_deg=14,
        lens=50,
        res=res,
        fill_height=0.78,
        fill_width=0.88,
    )
    info = json.loads(cam["studio_frame_info"])
    target = Vector(info["target_m"])
    setup_light_rig(scene, "dark_studio", cam, target, 0.12, macro=False)
    render_still(scene, out_path, res=res, webp=False)
    print(f"[studio_base] material swatch rendered: {out_path}")


if __name__ == "__main__":
    import argparse

    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    ap = argparse.ArgumentParser(description="studio_base.py self test")
    ap.add_argument("--selftest", default="")
    ap.add_argument("--samples", type=int, default=32)
    args = ap.parse_args(argv)
    if args.selftest:
        _selftest(args.selftest, samples=args.samples)
