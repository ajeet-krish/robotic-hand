#!/usr/bin/env python3
"""Generate the ten publication-grade Rev D FEA figures from actual Tet10 exterior surfaces."""

import json
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.colors as mcolors
from matplotlib.collections import PolyCollection, LineCollection
from matplotlib.patches import Patch
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mesh_tools as mt  # noqa: E402
import analytical_checks as ac  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "analysis" / "results"
FIG = ROOT / "analysis" / "figures"
FIG.mkdir(parents=True, exist_ok=True)

BLUE = "#1B4965"
VERMILION = "#B83A2D"
SLATE = "#52524E"
EMERALD = "#1E6B52"
AMBER = "#B45309"
GOLD = "#C48A1A"

SY_AL = 503.0
SY_STEEL = 1170.0

SCENARIOS = [
    ("Dynamic Bar Catch (600 N)", "dynamic_bar_catch_600N_weighted_medium.json"),
    ("Flat-Palm Wall Brace (250 N)", "flat_palm_wall_brace_250N_medium.json"),
    ("Sideways Crate Push (150 N)", "sideways_crate_push_150N_medium.json"),
    ("Valve Wrench Twist (5.0 N*m)", "valve_wrench_twist_5Nm_medium.json"),
    ("Power-Tool Pipe Clamp (120 N)", "power_tool_pipe_clamp_120N_medium.json"),
    ("Bracket Precision Pinch (40 N)", "bracket_precision_pinch_40N_medium.json"),
    ("Thumb Clip-Press Overload (60 N)", "thumb_clip_press_overload_60N_medium.json"),
    ("Conveyor Backwards Snag (50 N)", "conveyor_backwards_snag_50N_medium.json"),
    ("Closed-Fist Rack Bump (100 N)", "closed_fist_rack_bump_100N_medium.json"),
    ("Pinky Ulnar Bin Catch (40 N)", "pinky_ulnar_bin_catch_40N_governing_medium.json"),
]

REGIONS = [
    "ISO Wrist Flange",
    "Lower Palm Rails",
    "Dorsal Bridge",
    "Stepped MCP Pedestals",
    "Lower Actuator Anchor Ears",
    "Thumb Pronation Collar & CMC",
    "IMR Phalanges",
    "Pinky PIP Boss & Phalanx",
    "Coupler Bars",
    "Dowel Pins & Pushrods",
]


def apply_pub_style():
    plt.rcParams.update(
        {
            "figure.facecolor": "#FFFFFF",
            "axes.facecolor": "#FFFFFF",
            "axes.edgecolor": "#141413",
            "axes.linewidth": 0.9,
            "axes.titlesize": 10.5,
            "axes.titleweight": "semibold",
            "axes.labelsize": 9.5,
            "axes.labelcolor": "#141413",
            "axes.spines.top": False,
            "axes.spines.right": False,
            "font.family": "serif",
            "font.serif": ["DejaVu Serif", "Georgia", "Times New Roman"],
            "xtick.labelsize": 8.2,
            "ytick.labelsize": 8.2,
            "xtick.color": "#3F3E3B",
            "ytick.color": "#3F3E3B",
            "grid.color": "#D8D3C8",
            "grid.linestyle": "--",
            "grid.linewidth": 0.6,
            "legend.fontsize": 8.0,
            "legend.frameon": True,
            "legend.facecolor": "#FFFFFF",
            "legend.edgecolor": "#D8D3C8",
            "savefig.dpi": 300,
            "savefig.bbox": "tight",
            "savefig.pad_inches": 0.12,
        }
    )


def J(name):
    with open(RES / name) as f:
        return json.load(f)


def read_results_bin(mesh_rel, prefix):
    coords, tets = mt.parse_msh(ROOT / mesh_rel)
    path = RES / (Path(prefix).name + "_results.bin")
    with open(path, "rb") as f:
        nm = np.fromfile(f, dtype=np.int32, count=2)
        n_nodes, n_tets = int(nm[0]), int(nm[1])
        disp = np.fromfile(f, dtype=np.float64, count=3 * n_nodes).reshape(n_nodes, 3)
        vm = np.fromfile(f, dtype=np.float64, count=n_nodes) / 1e6
    if n_nodes != len(coords):
        raise RuntimeError(
            f"node count mismatch for {prefix}: {n_nodes} vs {len(coords)}"
        )
    return coords, tets, disp, vm


def read_modes_bin(prefix):
    path = RES / (Path(prefix).name + "_modes.bin")
    with open(path, "rb") as f:
        hdr = np.fromfile(f, dtype=np.int32, count=2)
        nmodes, n_nodes = int(hdr[0]), int(hdr[1])
        arr = np.fromfile(f, dtype=np.float32, count=nmodes * n_nodes * 3)
        modes = arr.reshape(nmodes, n_nodes, 3)
    return modes


def component_surface(coords, tets, comps, subdivide=False):
    tris_list = []
    for c in comps:
        if c not in tets:
            continue
        tris, t6, tri_t6 = mt.extract_surface_faces(coords, tets[c])
        if subdivide:
            tris_list.append(tris)
        else:
            tris_list.append(t6[:, :3].copy())
    if not tris_list:
        raise RuntimeError(f"no surface for {comps}")
    return np.vstack(tris_list)


def camera_project(pts, azim, elev):
    az = math.radians(azim)
    el = math.radians(elev)
    u = -math.sin(az) * pts[:, 0] + math.cos(az) * pts[:, 1]
    v = (
        -math.sin(el) * (math.cos(az) * pts[:, 0] + math.sin(az) * pts[:, 1])
        + math.cos(el) * pts[:, 2]
    )
    w = (
        math.cos(el) * (math.cos(az) * pts[:, 0] + math.sin(az) * pts[:, 1])
        + math.sin(el) * pts[:, 2]
    )
    return np.column_stack((u, v, w))


def render_surface(
    ax,
    pts,
    tris,
    vals,
    cmap_name="turbo",
    vmin=None,
    vmax=None,
    azim=-55,
    elev=22,
    shade=True,
    alpha=1.0,
    subsample=1,
    tri_mask=None,
):
    if tri_mask is not None:
        tris = tris[tri_mask]
    if subsample > 1:
        tris = tris[::subsample]
    if len(tris) == 0:
        ax.axis("off")
        return None
    cam = camera_project(pts, azim, elev)
    p0 = cam[tris[:, 0]]
    p1 = cam[tris[:, 1]]
    p2 = cam[tris[:, 2]]
    nvec = np.cross(p1 - p0, p2 - p0)
    nlen = np.linalg.norm(nvec, axis=1)
    nz = np.abs(nvec[:, 2]) / np.maximum(nlen, 1e-12)
    if vmin is None:
        vmin = float(np.min(vals))
    if vmax is None:
        vmax = float(np.max(vals))
    tri_vals = vals[tris].mean(axis=1)
    norm = mcolors.Normalize(vmin=vmin, vmax=vmax)
    cmap = plt.get_cmap(cmap_name)
    rgba = cmap(norm(tri_vals))
    if shade:
        sh = 0.72 + 0.28 * nz
        rgba[:, :3] = np.clip(rgba[:, :3] * sh[:, None], 0, 1)
    rgba[:, 3] = alpha
    depth = cam[tris, 2].mean(axis=1)
    order = np.argsort(depth)
    polys = np.stack([p0[order, :2], p1[order, :2], p2[order, :2]], axis=1)
    coll = PolyCollection(
        polys,
        facecolors=rgba[order],
        edgecolors=rgba[order],
        antialiaseds=False,
        linewidths=0.12,
    )
    ax.add_collection(coll)
    U = cam[tris, 0]
    V = cam[tris, 1]
    pad = 0.06 * max(U.max() - U.min(), V.max() - V.min(), 1e-6)
    ax.set_xlim(U.min() - pad, U.max() + pad)
    ax.set_ylim(V.min() - pad, V.max() + pad)
    ax.set_aspect("equal")
    ax.axis("off")
    sm = plt.cm.ScalarMappable(norm=norm, cmap=cmap)
    sm.set_array([])
    return sm


def add_cbar(
    fig, sm, ax, label, orientation="horizontal", fraction=0.05, pad=0.14, nticks=5
):
    if sm is None:
        return None
    cb = fig.colorbar(sm, ax=ax, orientation=orientation, fraction=fraction, pad=pad)
    cb.set_label(label, fontsize=8.2)
    cb.ax.tick_params(labelsize=7.2)
    cb.outline.set_linewidth(0.8)
    try:
        from matplotlib.ticker import MaxNLocator

        if orientation == "horizontal":
            cb.ax.xaxis.set_major_locator(MaxNLocator(nticks))
        else:
            cb.ax.yaxis.set_major_locator(MaxNLocator(nticks))
        cb.update_ticks()
    except Exception:
        pass
    return cb


def render_wireframe(ax, pts, tris, azim, elev, color="#333333", alpha=0.30, lw=0.10):
    cam = camera_project(pts, azim, elev)
    edges = np.vstack([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [0, 2]]])
    es = np.sort(edges, axis=1)
    es = np.unique(es, axis=0)
    segs = cam[es][:, :, :2]
    lc = LineCollection(segs, colors=color, linewidths=lw, alpha=alpha)
    ax.add_collection(lc)
    U = cam[:, 0]
    V = cam[:, 1]
    pad = 0.06 * max(np.ptp(U), np.ptp(V), 1e-6)
    xl = ax.get_xlim()
    yl = ax.get_ylim()
    ax.set_xlim(min(xl[0], U.min() - pad), max(xl[1], U.max() + pad))
    ax.set_ylim(min(yl[0], V.min() - pad), max(yl[1], V.max() + pad))
    return lc


def comp_peak(d, name):
    return float(
        d.get("component_stress", {}).get(name, {}).get("peak_elem_vm_MPa", 0.0)
    )


def region_yield_pct(d):
    palm = d["palm_regions"]
    cr = d["component_regions"]
    cs = d["component_stress"]

    def cmax(names):
        return max(comp_peak(d, n) for n in names if n in cs)

    al_rows = [
        max(
            palm["wrist_junction_z_le_20mm_peak_vm_MPa"],
            palm["wrist_junction_10_to_25mm_peak_vm_MPa"],
            palm["wrist_bolt_lug_peak_vm_MPa"],
        ),
        palm["lower_palm_rail_peak_vm_MPa"],
        palm["dorsal_bridge_peak_vm_MPa"],
        palm["mcp_pedestal_peak_vm_MPa"],
        palm["actuator_anchor_clevis_peak_vm_MPa"],
        max(
            cr["thumb_pron_collar_peak_vm_MPa"],
            cr["thumb_swivel_lug_peak_vm_MPa"],
            cr["thumb_cmc_housing_peak_vm_MPa"],
            cr["thumb_cmc_yoke_peak_vm_MPa"],
        ),
        cmax(
            [
                f"{f}_{p}"
                for f in ("index", "middle", "ring")
                for p in ("proximal", "middle", "distal")
            ]
        ),
        max(
            cr["pinky_pip_boss_peak_vm_MPa"],
            cr["pinky_proximal_clevis_peak_vm_MPa"],
            cmax(["pinky_proximal", "pinky_middle", "pinky_distal"]),
        ),
        cmax(
            [
                f"{f}_link{k}"
                for f in ("index", "middle", "ring", "pinky")
                for k in (1, 2)
            ]
            + ["thumb_link1"]
        ),
    ]
    steel_names = [n for n, v in cs.items() if v.get("material") == "17-4PH H900"]
    steel_peak = max(comp_peak(d, n) for n in steel_names) if steel_names else 0.0
    rows = [v / SY_AL * 100.0 for v in al_rows] + [steel_peak / SY_STEEL * 100.0]
    return rows


def pinky_governing():
    a = J("pinky_ulnar_bin_catch_40N_posX_medium.json")
    b = J("pinky_ulnar_bin_catch_40N_negX_medium.json")
    return a if a["global_peak_elem_vm_MPa"] >= b["global_peak_elem_vm_MPa"] else b


# ------------------------- Figure 01 -------------------------
def fig01():
    data = []
    for name, fn in SCENARIOS:
        if name == "Pinky Ulnar Bin Catch (40 N)":
            d = pinky_governing()
        else:
            d = J(fn)
        data.append(region_yield_pct(d))
    mat = np.array(data).T  # rows regions, cols scenarios
    fig, ax = plt.subplots(figsize=(14.2, 6.4))
    im = ax.imshow(
        mat,
        aspect="auto",
        cmap="turbo",
        vmin=0.0,
        vmax=max(60.0, float(np.ceil(mat.max() / 5) * 5)),
    )
    ax.set_xticks(np.arange(len(SCENARIOS)))
    ax.set_xticklabels([s[0] for s in SCENARIOS], rotation=32, ha="right", fontsize=8.0)
    ax.set_yticks(np.arange(len(REGIONS)))
    ax.set_yticklabels(REGIONS, fontsize=8.4)
    for i in range(mat.shape[0]):
        for j in range(mat.shape[1]):
            v = mat[i, j]
            color = "white" if v > 38 else "#111111"
            ax.text(
                j, i, f"{v:.1f}", ha="center", va="center", fontsize=6.8, color=color
            )
    ax.set_title(
        "Rev D regional stress as % of material yield across the 10 static industrial scenarios\n"
        "sigma_VM / S_y x 100% (integration-point peak per region; Al 7075-T6 S_y = 503 MPa, 17-4PH S_y = 1170 MPa)",
        fontsize=10.6,
    )
    cb = fig.colorbar(im, ax=ax, orientation="vertical", fraction=0.025, pad=0.015)
    cb.set_label("Stress as % of material yield", fontsize=8.5)
    fig.subplots_adjust(left=0.22, right=0.94, bottom=0.24, top=0.87)
    out = FIG / "01_regional_stress_heatmap.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 02 -------------------------
def fig02():
    labels, al_fos, st_fos = [], [], []
    for name, fn in SCENARIOS:
        d = pinky_governing() if name == "Pinky Ulnar Bin Catch (40 N)" else J(fn)
        labels.append(name)
        al_fos.append(float(d["min_yield_fos_aluminum"]))
        st_fos.append(float(d["min_yield_fos_steel"]))
    x = np.arange(len(labels))
    w = 0.38
    fig, ax = plt.subplots(figsize=(13.8, 5.4))
    al_plot = [min(v, 100.0) for v in al_fos]
    st_plot = [min(v, 100.0) for v in st_fos]
    b1 = ax.bar(
        x - w / 2,
        al_plot,
        width=w,
        color=BLUE,
        edgecolor="#1A1A18",
        lw=0.5,
        label="Al 7075-T6 minimum FoS",
    )
    b2 = ax.bar(
        x + w / 2,
        st_plot,
        width=w,
        color=AMBER,
        edgecolor="#1A1A18",
        lw=0.5,
        label="17-4PH H900 minimum FoS",
    )
    for b, v in zip(b1, al_fos):
        txt = ">100 (unloaded)" if v > 100 else f"{v:.2f}"
        ax.text(
            b.get_x() + b.get_width() / 2,
            min(v, 100.0) * 1.06,
            txt,
            ha="center",
            va="bottom",
            fontsize=6.6,
            rotation=90 if v > 100 else 0,
        )
    for b, v in zip(b2, st_fos):
        txt = ">100 (unloaded)" if v > 100 else f"{v:.2f}"
        ax.text(
            b.get_x() + b.get_width() / 2,
            min(v, 100.0) * 1.06,
            txt,
            ha="center",
            va="bottom",
            fontsize=6.6,
            rotation=90 if v > 100 else 0,
        )
    ax.axhline(2.0, color=VERMILION, lw=2.0, linestyle="--", zorder=5)
    ax.set_yscale("log")
    ax.set_ylim(1.0, 100.0)
    ax.set_xticks(x)
    ax.set_xticklabels(labels, rotation=28, ha="right", fontsize=8.0)
    ax.set_ylabel("Minimum yield safety factor (log scale, capped at 100)")
    ax.set_title(
        "Material-specific minimum yield safety factor across the 10 static industrial scenarios"
    )
    ax.grid(True, axis="y", which="both")
    ax.legend(
        handles=[
            plt.Line2D([0], [0], color=BLUE, lw=6, label="Al 7075-T6 minimum FoS"),
            plt.Line2D([0], [0], color=AMBER, lw=6, label="17-4PH H900 minimum FoS"),
            plt.Line2D([0], [0], color=VERMILION, lw=2.0, linestyle="--", label="FoS = 2.0 design line"),
        ],
        loc="upper left",
        fontsize=8.0,
    )
    fig.subplots_adjust(left=0.08, right=0.99, bottom=0.25, top=0.90)
    out = FIG / "02_component_safety_factors.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


def contour_panel(
    ax,
    fig,
    mesh_rel,
    prefix,
    comps,
    title,
    subtitle,
    azim=-55,
    elev=20,
    bbox=None,
    cmap="turbo",
    vmax=None,
    cbar_label="von Mises (MPa)",
):
    coords, tets, disp, vm = read_results_bin(mesh_rel, prefix)
    tris = component_surface(coords, tets, comps, subdivide=False)
    mask = None
    if bbox is not None:
        x0, x1, y0, y1, z0, z1 = bbox
        cen = coords[tris].mean(axis=1)
        mask = (
            (cen[:, 0] >= x0)
            & (cen[:, 0] <= x1)
            & (cen[:, 1] >= y0)
            & (cen[:, 1] <= y1)
            & (cen[:, 2] >= z0)
            & (cen[:, 2] <= z1)
        )
    if vmax is None:
        vmax = float(np.percentile(vm[np.unique(tris)], 99.5)) * 1.05
        vmax = max(vmax, 1.0)
    sm = render_surface(
        ax,
        coords,
        tris,
        vm,
        cmap,
        vmin=0.0,
        vmax=vmax,
        azim=azim,
        elev=elev,
        shade=True,
        alpha=0.96,
        tri_mask=mask,
    )
    ax.set_title(title, fontsize=9.6)
    ax.text(
        0.5,
        -0.015,
        subtitle,
        transform=ax.transAxes,
        ha="center",
        va="top",
        fontsize=6.8,
        color=SLATE,
    )
    add_cbar(
        fig,
        sm,
        ax,
        cbar_label,
        orientation="horizontal",
        fraction=0.05,
        pad=0.16,
        nticks=4,
    )
    return sm


def structural_comps(tets):
    return [k for k in tets if not k.endswith("_pad")]


def fmt_peak(meta, comp):
    c = meta["component_stress"][comp]
    return (
        f"{comp}: integration-point peak {c['peak_elem_vm_MPa']:.1f} MPa, "
        f"nodal-averaged {c['peak_nodal_vm_MPa']:.1f} MPa"
    )


# ------------------------- Figure 03 -------------------------
def fig03():
    fig, axes = plt.subplots(2, 2, figsize=(13.6, 11.2))
    m3 = "analysis/meshes/hand_pose3_fist_medium.msh"
    m1 = "analysis/meshes/hand_pose1_open_medium.msh"
    coords3, tets3 = mt.parse_msh(ROOT / m3)
    comps3 = structural_comps(tets3)
    d_bar = J("overhead_bar_hang_350N_weighted_medium.json")
    contour_panel(
        axes[0, 0],
        fig,
        m3,
        "overhead_bar_hang_350N_weighted_medium",
        comps3,
        "(a) Overhead Bar Hang (350 N), Pose 3 closed fist",
        fmt_peak(d_bar, d_bar["min_yield_fos_aluminum_component"]),
        azim=-58,
        elev=22,
    )
    d_catch = J("dynamic_bar_catch_600N_weighted_medium.json")
    comps_zoom = [c for c in comps3 if c.startswith("middle_") or c == "palm_frame"]
    contour_panel(
        axes[0, 1],
        fig,
        m3,
        "dynamic_bar_catch_600N_weighted_medium",
        comps_zoom,
        "(b) Dynamic Bar Catch (600 N) zoom: Middle MCP/PIP pins & dorsal bridge",
        fmt_peak(d_catch, "middle_proximal"),
        azim=-72,
        elev=18,
        bbox=(-25, 5, -12, 52, 60, 108),
    )
    d_wall = J("flat_palm_wall_brace_250N_medium.json")
    comps_palm = ["palm_frame"]
    contour_panel(
        axes[1, 0],
        fig,
        m1,
        "flat_palm_wall_brace_250N_medium",
        comps_palm,
        "(c) Flat-Palm Wall Brace (250 N) zoom: ISO wrist flange fillets & lower rails",
        fmt_peak(d_wall, "palm_frame")
        + f"; applied wrist moment {np.linalg.norm(d_wall['equilibrium']['applied_moment_Nm']):.2f} N*m",
        azim=-78,
        elev=14,
        bbox=(-56, 46, -34, 34, 0, 48),
    )
    d_crate = J("sideways_crate_push_150N_medium.json")
    contour_panel(
        axes[1, 1],
        fig,
        m3,
        "sideways_crate_push_150N_medium",
        ["palm_frame"],
        "(d) Sideways Crate Push (150 N) zoom: wrist bolt lugs & lateral rails",
        fmt_peak(d_crate, "palm_frame")
        + f"; lower palm rail peak {d_crate['palm_regions']['lower_palm_rail_peak_vm_MPa']:.1f} MPa",
        azim=-82,
        elev=16,
        bbox=(-56, 46, -34, 34, 0, 88),
    )
    fig.suptitle(
        "Rev D heavy-duty suspension and bracing: Tet10 exterior von Mises contours",
        fontsize=12.2,
        y=0.995,
    )
    fig.subplots_adjust(
        left=0.02, right=0.98, bottom=0.06, top=0.93, hspace=0.36, wspace=0.10
    )
    out = FIG / "03_bar_hang_and_wrist_contours.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 04 -------------------------
def fig04():
    fig, axes = plt.subplots(2, 2, figsize=(13.6, 11.2))
    m3 = "analysis/meshes/hand_pose3_fist_medium.msh"
    m2 = "analysis/meshes/hand_pose2_pinch_medium.msh"
    m4 = "analysis/meshes/hand_pose4_thumbs_up_medium.msh"
    coords3, tets3 = mt.parse_msh(ROOT / m3)
    comps3 = structural_comps(tets3)
    d_tw = J("valve_wrench_twist_4Nm_medium.json")
    contour_panel(
        axes[0, 0],
        fig,
        m3,
        "valve_wrench_twist_4Nm_medium",
        comps3,
        "(a) Valve Wrench Twist (4.0 N*m), Pose 3",
        f"twist {d_tw['wrench_twist_angle_deg']:.4f} deg; stiffness {d_tw['wrench_torsional_stiffness_Nm_per_deg']:.2f} N*m/deg; "
        f"Al FoS {d_tw['min_yield_fos_aluminum']:.2f}",
        azim=-58,
        elev=22,
    )
    d_pipe = J("power_tool_pipe_clamp_120N_medium.json")
    contour_panel(
        axes[0, 1],
        fig,
        m3,
        "power_tool_pipe_clamp_120N_medium",
        comps3,
        "(b) Power-Tool Pipe Clamp (120 N), Pose 3",
        fmt_peak(d_pipe, d_pipe["min_yield_fos_aluminum_component"]),
        azim=-52,
        elev=20,
    )
    d_pinch = J("bracket_precision_pinch_40N_medium.json")
    coords2, tets2 = mt.parse_msh(ROOT / m2)
    pinch_comps = [
        "index_proximal",
        "index_middle",
        "index_distal",
        "index_link1",
        "index_link2",
        "thumb_proximal",
        "thumb_distal",
        "thumb_link1",
        "thumb_pron_collar",
        "thumb_swivel_lug",
        "thumb_cmc_yoke",
        "thumb_cmc_housing",
    ]
    contour_panel(
        axes[1, 0],
        fig,
        m2,
        "bracket_precision_pinch_40N_medium",
        pinch_comps,
        "(c) Bracket Precision Pinch (40 N), Pose 2: Index + Thumb",
        f"pad closure deflection {d_pinch['pad_closure_deflection_mm']:.4f} mm; "
        f"Al FoS {d_pinch['min_yield_fos_aluminum']:.2f}",
        azim=-66,
        elev=18,
    )
    d_thumb = J("thumb_clip_press_overload_60N_medium.json")
    coords4, tets4 = mt.parse_msh(ROOT / m4)
    thumb_comps = [
        "thumb_proximal",
        "thumb_distal",
        "thumb_link1",
        "thumb_pron_collar",
        "thumb_swivel_lug",
        "thumb_cmc_yoke",
        "thumb_cmc_housing",
        "palm_frame",
    ]
    contour_panel(
        axes[1, 1],
        fig,
        m4,
        "thumb_clip_press_overload_60N_medium",
        thumb_comps,
        "(d) Thumb Clip-Press Overload (60 N) zoom: pronation collar, Ø10 mm journal, Ø20 mm palm boss",
        f"thumb_pron_collar {d_thumb['component_stress']['thumb_pron_collar']['peak_elem_vm_MPa']:.1f} MPa; "
        f"thumb_swivel_lug {d_thumb['component_stress']['thumb_swivel_lug']['peak_elem_vm_MPa']:.1f} MPa",
        azim=-62,
        elev=18,
        bbox=(-84, -20, 12, 72, 14, 90),
    )
    fig.suptitle(
        "Rev D manipulation and thumb load path: Tet10 exterior von Mises contours",
        fontsize=12.2,
        y=0.995,
    )
    fig.subplots_adjust(
        left=0.02, right=0.98, bottom=0.06, top=0.93, hspace=0.36, wspace=0.10
    )
    out = FIG / "04_manipulation_and_thumb_contours.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 05 -------------------------
def fig05():
    fig, axes = plt.subplots(1, 3, figsize=(17.6, 6.4))
    m1 = "analysis/meshes/hand_pose1_open_medium.msh"
    m3 = "analysis/meshes/hand_pose3_fist_medium.msh"
    coords1, tets1 = mt.parse_msh(ROOT / m1)
    comps1 = structural_comps(tets1)
    d_snag = J("conveyor_backwards_snag_50N_medium.json")
    snag_comps = [
        c
        for c in comps1
        if c.startswith("index_") or c == "palm_frame" or c.startswith("actuator_1")
    ]
    contour_panel(
        axes[0],
        fig,
        m1,
        "conveyor_backwards_snag_50N_medium",
        snag_comps,
        "(a) Conveyor Backwards Snag (50 N)\nIndex horn & dorsal bridge",
        f"index_proximal horn {d_snag['component_regions']['index_proximal_horn_peak_vm_MPa']:.1f} MPa; "
        f"dorsal bridge {d_snag['palm_regions']['dorsal_bridge_peak_vm_MPa']:.1f} MPa",
        azim=-62,
        elev=18,
        bbox=(-46, 10, -16, 36, 54, 142),
    )
    d_rack = J("closed_fist_rack_bump_100N_medium.json")
    coords3, tets3 = mt.parse_msh(ROOT / m3)
    rack_comps = ["palm_frame"] + [
        f"actuator_{k}_{p}"
        for k in (1, 2, 3, 4)
        for p in ("housing", "collar", "clevis", "slider_rod")
    ]
    contour_panel(
        axes[1],
        fig,
        m3,
        "closed_fist_rack_bump_100N_medium",
        rack_comps,
        "(b) Closed-Fist Rack Bump (100 N)\nLower actuator anchor ears & dorsal bridge",
        f"lower actuator anchor ears {d_rack['palm_regions']['actuator_anchor_clevis_peak_vm_MPa']:.1f} MPa; "
        f"dorsal bridge {d_rack['palm_regions']['dorsal_bridge_peak_vm_MPa']:.1f} MPa",
        azim=-74,
        elev=16,
        bbox=(-44, 44, -32, 28, 14, 100),
    )
    d_pinky = pinky_governing()
    pinky_comps = [c for c in comps1 if c.startswith("pinky_") or c == "palm_frame"]
    contour_panel(
        axes[2],
        fig,
        m1,
        "pinky_ulnar_bin_catch_40N_posX_medium"
        if J("pinky_ulnar_bin_catch_40N_posX_medium.json")["global_peak_elem_vm_MPa"]
        >= J("pinky_ulnar_bin_catch_40N_negX_medium.json")["global_peak_elem_vm_MPa"]
        else "pinky_ulnar_bin_catch_40N_negX_medium",
        pinky_comps,
        "(c) Pinky Ulnar Bin Catch (40 N)\nClosed 360-degree PIP boss & Z = 77 mm ulnar deck",
        f"pinky PIP boss {d_pinky['component_regions']['pinky_pip_boss_peak_vm_MPa']:.1f} MPa; "
        f"ulnar deck {d_pinky['palm_regions']['pinky_ulnar_deck_peak_vm_MPa']:.1f} MPa",
        azim=-64,
        elev=18,
        bbox=(16, 46, -24, 34, 60, 170),
    )
    fig.suptitle(
        "Rev D factory fault, snag, and impact abuse: Tet10 exterior von Mises contours",
        fontsize=12.2,
        y=0.995,
    )
    fig.subplots_adjust(left=0.01, right=0.99, bottom=0.10, top=0.86, wspace=0.10)
    out = FIG / "05_fault_snag_pinky_bump_contours.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 06 -------------------------
def fig06():
    fig, axes = plt.subplots(1, 3, figsize=(17.6, 6.4))
    m = "analysis/meshes/actuator_submodel_medium.msh"
    coords, tets = mt.parse_msh(ROOT / m)
    comps = list(tets.keys())
    d_t = J("slotted_actuator_drive_tension_600N_medium.json")
    d_c = J("slotted_actuator_drive_compression_250N_medium.json")
    ana = J("analytical_checks.json")
    contour_panel(
        axes[0],
        fig,
        m,
        "slotted_actuator_drive_tension_600N_medium",
        comps,
        "(a) Slotted Actuator Drive Submodel\nPeak snag tension 600 N, full exterior",
        f"lead screw {d_t['component_stress']['actuator_1_screw']['peak_elem_vm_MPa']:.1f} MPa; "
        f"clevis {d_t['component_stress']['actuator_1_clevis']['peak_elem_vm_MPa']:.1f} MPa; "
        f"min FoS {min(d_t['min_yield_fos_aluminum'], d_t['min_yield_fos_steel']):.2f}",
        azim=-58,
        elev=18,
    )
    key_c = d_t["key_centroid_mm"]
    bbox_key = (
        key_c[0] - 12,
        key_c[0] + 12,
        key_c[1] - 12,
        key_c[1] + 12,
        key_c[2] - 14,
        key_c[2] + 14,
    )
    contour_panel(
        axes[1],
        fig,
        m,
        "slotted_actuator_drive_tension_600N_medium",
        [
            "actuator_1_housing",
            "actuator_1_nut",
            "actuator_1_slider_rod",
            "actuator_1_collar",
        ],
        "(b) Cutaway zoom: traveling anti-rotation key\nbearing on dark Al 7075 barrel slot wall",
        f"key {d_t['submodel_regions']['anti_rotation_key_peak_vm_MPa']:.1f} MPa; "
        f"slot wall {d_t['submodel_regions']['barrel_palmar_slot_wall_peak_vm_MPa']:.1f} MPa; "
        f"nut torque {d_t['nut_torque_Nm']:.4f} N*m",
        azim=-68,
        elev=20,
        bbox=bbox_key,
    )
    clevis_c = d_c["key_centroid_mm"]
    # show pushrod, jam nut, clevis region under compression
    comps_c = [
        "actuator_1_slider_rod",
        "actuator_1_jam_nut",
        "actuator_1_clevis",
        "actuator_1_nut",
    ]
    contour_panel(
        axes[2],
        fig,
        m,
        "slotted_actuator_drive_compression_250N_medium",
        comps_c,
        "(c) Hollow 17-4PH pushrod, hex jam nut,\nand clevis yoke ear tear-out zoom",
        f"pushrod {d_c['submodel_regions']['hollow_pushrod_peak_vm_MPa']:.1f} MPa; "
        f"clevis ear {d_c['submodel_regions']['clevis_ear_tearout_peak_vm_MPa']:.1f} MPa; "
        f"bump compression buckling FoS {ana['buckling']['pushrod_rows'][-1]['buckling_fos']:.1f}",
        azim=-62,
        elev=18,
    )
    fig.suptitle(
        "Rev D Slotted Actuator Drive Submodel: high-resolution Tet10 exterior von Mises contours",
        fontsize=12.0,
        y=0.995,
    )
    fig.subplots_adjust(left=0.01, right=0.99, bottom=0.10, top=0.86, wspace=0.10)
    out = FIG / "06_slotted_actuator_drive_stress.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 07 -------------------------
def fig07():
    ana = J("analytical_checks.json")
    cases = [
        (
            "Bracket Precision Pinch (40 N)",
            "pinch_40N",
            "bracket_precision_pinch_40N_medium.json",
            "index",
        ),
        (
            "Overhead Bar Hang (350 N)",
            "bar_hang_350N_weighted",
            "overhead_bar_hang_350N_weighted_medium.json",
            "index",
        ),
        (
            "Conveyor Backwards Snag (50 N)",
            "snag_50N",
            "conveyor_backwards_snag_50N_medium.json",
            "index",
        ),
        (
            "Closed-Fist Rack Bump (100 N)",
            "rack_bump_100N",
            "closed_fist_rack_bump_100N_medium.json",
            "index",
        ),
    ]
    # Panel (a): signed analytical member forces with FEA magnitude markers
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15.0, 5.6))
    x = np.arange(len(cases))
    width = 0.24
    members = [("Actuator", "actuator"), ("Link1", "link1"), ("Link2", "link2")]
    for mi, (mlabel, mkey) in enumerate(members):
        signed = []
        fea_vals = []
        for cname, key, fn, finger in cases:
            r = ana["ideal_pin_fbd"][key]
            if key in ("rack_bump_100N", "bar_hang_350N_weighted", "bar_catch_600N_weighted"):
                r = r[finger]
            signed.append(
                r["analytical"][f"{mkey}_signed_N"]
                if mkey != "actuator"
                else r["analytical"]["actuator_signed_N"]
            )
            d = J(fn)
            if mkey == "actuator":
                j = ac.find_joint(
                    d,
                    [f"{finger}_proximal", f"actuator_{ac.FINGER_ACT[finger]}_clevis"],
                )
                fea_vals.append(float(j["peak_reaction_N"]) if j else 0.0)
            else:
                links = ac.link_axial_forces(d)
                lname = f"{finger}_{mkey}"
                fea_vals.append(abs(links.get(lname, {}).get("abs_axial_N", 0.0)))
        signed = np.array(signed)
        colors = [VERMILION if v >= 0 else BLUE for v in signed]
        ax1.bar(
            x + (mi - 1) * width,
            signed,
            width=width,
            color=colors,
            edgecolor="#1A1A18",
            lw=0.4,
            alpha=0.88,
        )
        ax1.plot(
            x + (mi - 1) * width,
            fea_vals,
            "D",
            color="#111111",
            ms=4.2,
            label="Tied-FEA magnitude" if mi == 0 else None,
        )
        ax1.plot(
            x + (mi - 1) * width,
            -np.array(fea_vals),
            "D",
            color="#111111",
            ms=4.2,
            alpha=0.25,
        )
    ax1.axhline(0.0, color="#141413", lw=0.8)
    ax1.set_xticks(x)
    ax1.set_xticklabels([c[0] for c in cases], rotation=18, ha="right", fontsize=7.8)
    ax1.set_ylabel(
        "Signed member force (N)\npositive = compression, negative = tension"
    )
    ax1.set_title(
        "(a) Ideal-pin 9x9 FBD vs tied-FEA member forces\n(Actuator, Link1, Link2; index finger)"
    )
    ax1.grid(True, axis="y")
    ax1.legend(
        handles=[
            Patch(facecolor=VERMILION, label="Compression"),
            Patch(facecolor=BLUE, label="Tension"),
            plt.Line2D(
                [0],
                [0],
                marker="D",
                color="#111111",
                lw=0,
                ms=4.5,
                label="Tied-FEA magnitude",
            ),
        ],
        loc="best",
        fontsize=7.6,
    )

    # Panel (b): bore bearing stress FEA vs FBD + ideal-pin buckling FoS
    labels_b, fea_b, fbd_b, buck = [], [], [], []
    for cname, key, fn, finger in cases:
        sb = ana["pin_shear_bearing"]["cases"][cname]
        # governing joint by max bearing stress
        jd = max(
            sb["joints"].items(),
            key=lambda kv: kv[1].get("fea_bore_bearing_MPa") or 0.0,
        )
        labels_b.append(cname + f"\n({jd[0]})")
        fea_b.append(jd[1].get("fea_bore_bearing_MPa") or 0.0)
        fbd_b.append(jd[1].get("fbd_bore_bearing_MPa") or 0.0)
        # ideal-pin buckling FoS for this scenario
        if key == "pinch_40N":
            r = ana["ideal_pin_fbd"]["pinch_40N"]
            vals = []
            for lk in ("link1", "link2"):
                L = r["geometry_mm"][f"{lk}_length_mm"]
                Pcr = (
                    math.pi**2
                    * 71.7e9
                    * ana["buckling"]["link_I_min_m4"]
                    / (L * 1e-3) ** 2
                )
                comp = max(0.0, r["analytical"][f"{lk}_signed_N"])
                vals.append(Pcr / comp if comp > 1e-6 else 1e9)
            buck.append(min(vals))
        elif key == "snag_50N":
            r = ana["ideal_pin_fbd"]["snag_50N"]
            vals = []
            for lk in ("link1", "link2"):
                L = r["geometry_mm"][f"{lk}_length_mm"]
                Pcr = (
                    math.pi**2
                    * 71.7e9
                    * ana["buckling"]["link_I_min_m4"]
                    / (L * 1e-3) ** 2
                )
                comp = max(0.0, r["analytical"][f"{lk}_signed_N"])
                vals.append(Pcr / comp if comp > 1e-6 else 1e9)
            buck.append(min(vals))
        elif key == "bar_hang_350N_weighted":
            r = ana["ideal_pin_fbd"]["bar_hang_350N_weighted"]["index"]
            vals = []
            for lk in ("link1", "link2"):
                L = r["geometry_mm"][f"{lk}_length_mm"]
                Pcr = (
                    math.pi**2
                    * 71.7e9
                    * ana["buckling"]["link_I_min_m4"]
                    / (L * 1e-3) ** 2
                )
                comp = max(0.0, r["analytical"][f"{lk}_signed_N"])
                vals.append(Pcr / comp if comp > 1e-6 else 1e9)
            buck.append(min(vals))
        else:
            r = ana["ideal_pin_fbd"]["rack_bump_100N"]["index"]
            vals = []
            for lk in ("link1", "link2"):
                L = r["geometry_mm"][f"{lk}_length_mm"]
                Pcr = (
                    math.pi**2
                    * 71.7e9
                    * ana["buckling"]["link_I_min_m4"]
                    / (L * 1e-3) ** 2
                )
                comp = max(0.0, r["analytical"][f"{lk}_signed_N"])
                vals.append(Pcr / comp if comp > 1e-6 else 1e9)
            buck.append(min(vals))
    xb = np.arange(len(labels_b))
    ax2.bar(
        xb - 0.18,
        fea_b,
        width=0.34,
        color=BLUE,
        edgecolor="#1A1A18",
        lw=0.4,
        label="Tied-FEA bore bearing",
    )
    ax2.bar(
        xb + 0.18,
        fbd_b,
        width=0.34,
        color=AMBER,
        edgecolor="#1A1A18",
        lw=0.4,
        label="Ideal-pin FBD bore bearing",
    )
    ax2.set_xticks(xb)
    ax2.set_xticklabels(labels_b, rotation=18, ha="right", fontsize=7.4)
    ax2.set_ylabel("Ø3.10 H7 Al 7075-T6 bore bearing stress (MPa)")
    ax2.set_title("(b) Ø3.10 H7 bore bearing parity and ideal-pin Euler buckling FoS")
    ax2.grid(True, axis="y")
    ax2b = ax2.twinx()
    ax2b.plot(
        xb,
        [min(v, 50.0) for v in buck],
        "o-",
        color=EMERALD,
        lw=1.8,
        ms=5.5,
        label="Ideal-pin buckling FoS (capped 50)",
    )
    ax2b.set_ylabel("Ideal-pin Euler buckling FoS (log)", color=EMERALD)
    ax2b.set_yscale("log")
    ax2b.tick_params(axis="y", colors=EMERALD)
    ax2b.spines["right"].set_visible(True)
    ax2b.spines["right"].set_color(EMERALD)
    h1, l1 = ax2.get_legend_handles_labels()
    h2, l2 = ax2b.get_legend_handles_labels()
    ax2.legend(h1 + h2, l1 + l2, loc="upper left", fontsize=7.4)
    fig.suptitle(
        "Rev D joint load transfer, shear/bearing parity, and Euler buckling margins",
        fontsize=12.0,
        y=0.99,
    )
    fig.subplots_adjust(left=0.07, right=0.93, bottom=0.24, top=0.84, wspace=0.28)
    out = FIG / "07_joint_load_transfer_and_buckling.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 08 -------------------------
def fig08():
    specs = [
        (
            "Overhead Bar Hang (350 N)",
            "analysis/meshes/hand_pose3_fist_medium.msh",
            "overhead_bar_hang_350N_weighted_medium",
            20.0,
            -55,
            18,
        ),
        (
            "Flat-Palm Wall Brace (250 N)",
            "analysis/meshes/hand_pose1_open_medium.msh",
            "flat_palm_wall_brace_250N_medium",
            22.0,
            -58,
            16,
        ),
        (
            "Valve Wrench Twist (4.0 N*m)",
            "analysis/meshes/hand_pose3_fist_medium.msh",
            "valve_wrench_twist_4Nm_medium",
            14.0,
            -55,
            18,
        ),
        (
            "Conveyor Backwards Snag (50 N)",
            "analysis/meshes/hand_pose1_open_medium.msh",
            "conveyor_backwards_snag_50N_medium",
            25.0,
            -55,
            16,
        ),
    ]
    fig = plt.figure(figsize=(16.8, 8.8))
    gs = fig.add_gridspec(2, 4, height_ratios=[1.25, 1.0], hspace=0.28, wspace=0.10)
    for col, (title, mesh_rel, prefix, scale, azim, elev) in enumerate(specs):
        ax = fig.add_subplot(gs[0, col])
        coords, tets, disp, vm = read_results_bin(mesh_rel, prefix)
        meta = J(prefix + ".json")
        comps = structural_comps(tets)
        tris = component_surface(coords, tets, comps, subdivide=False)
        mag_mm = np.linalg.norm(disp, axis=1) * 1000.0
        pts_def = coords + scale * disp * 1000.0
        sm = render_surface(
            ax,
            pts_def,
            tris,
            mag_mm,
            "viridis",
            azim=azim,
            elev=elev,
            shade=False,
            alpha=0.92,
        )
        render_wireframe(
            ax, coords, tris, azim, elev, color="#2A2A2A", alpha=0.28, lw=0.08
        )
        ax.set_title(
            f"{title}\nmax disp {meta['max_displacement_mm']:.3f} mm ({scale:.0f}x)",
            fontsize=8.8,
        )
        ax.text(
            0.5,
            -0.01,
            "wireframe = undeformed; colour = deflected",
            transform=ax.transAxes,
            ha="center",
            va="top",
            fontsize=6.4,
            color=SLATE,
        )
        add_cbar(
            fig,
            sm,
            ax,
            "Displacement (mm)",
            orientation="horizontal",
            fraction=0.05,
            pad=0.18,
            nticks=4,
        )

    # Bottom compliance curves
    axc = fig.add_subplot(gs[1, :])
    curves = []
    # Overhead bar hang weighted (index distal vertical deflection)
    bar350 = J("overhead_bar_hang_350N_weighted_medium.json")
    bar600 = J("dynamic_bar_catch_600N_weighted_medium.json")
    curves.append(
        (
            "Overhead Bar Hang (index distal, -Z)",
            [0, 350, 600],
            [
                0.0,
                bar350["deflections"]["index_distal_palmar"][
                    "deflection_along_load_mm"
                ],
                bar600["deflections"]["index_distal_palmar"][
                    "deflection_along_load_mm"
                ],
            ],
            BLUE,
            "o",
        )
    )
    p20 = J("bracket_precision_pinch_20N_medium.json")
    p40 = J("bracket_precision_pinch_40N_medium.json")
    curves.append(
        (
            "Bracket Precision Pinch (pad closure)",
            [0, 20, 40],
            [0.0, p20["pad_closure_deflection_mm"], p40["pad_closure_deflection_mm"]],
            EMERALD,
            "s",
        )
    )
    s25 = J("conveyor_backwards_snag_25N_medium.json")
    s50 = J("conveyor_backwards_snag_50N_medium.json")
    curves.append(
        (
            "Conveyor Backwards Snag (index tip, -Y)",
            [0, 25, 50],
            [
                0.0,
                s25["deflections"]["index_fingertip"]["deflection_along_load_mm"],
                s50["deflections"]["index_fingertip"]["deflection_along_load_mm"],
            ],
            VERMILION,
            "^",
        )
    )
    th = J("thumb_clip_press_overload_60N_medium.json")
    curves.append(
        (
            "Thumb Clip-Press Overload (thumb tip)",
            [0, 60],
            [0.0, th["deflections"]["thumb_tip"]["deflection_along_load_mm"]],
            AMBER,
            "D",
        )
    )
    cr = J("sideways_crate_push_150N_medium.json")
    cr_def = np.mean(
        [
            cr["deflections"][f"{f}_lateral_side"]["lateral_deflection_mm"]
            for f in ("index", "middle", "ring", "pinky")
        ]
    )
    curves.append(
        ("Sideways Crate Push (finger lateral)", [0, 150], [0.0, cr_def], GOLD, "v")
    )
    for label, loads, defl, color, marker in curves:
        axc.plot(
            loads,
            defl,
            marker=marker,
            color=color,
            lw=2.0,
            ms=6,
            mec="#1A1A18",
            label=label,
        )
    axc.set_xlabel("Applied load (N)")
    axc.set_ylabel("Fingertip / pad deflection (mm)")
    axc.set_title("Directional linear-elastic compliance curves")
    axc.grid(True)
    axc.legend(loc="upper left", fontsize=7.8, ncol=2)
    fig.suptitle(
        "Rev D deflected shapes and directional compliance", fontsize=12.0, y=0.985
    )
    fig.subplots_adjust(left=0.03, right=0.98, bottom=0.08, top=0.89)
    out = FIG / "08_deflected_shapes_and_compliance.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 09 -------------------------
def fig09():
    d_open = J("modal_open_hand_pose1_medium.json")
    d_closed = J("modal_closed_fist_pose3_medium.json")
    f_open = d_open["frequencies_hz"]
    f_closed = d_closed["frequencies_hz"]
    fig = plt.figure(figsize=(16.2, 9.4))
    gs = fig.add_gridspec(2, 4, height_ratios=[1.1, 1.0], hspace=0.35, wspace=0.08)
    axb = fig.add_subplot(gs[0, :])
    x = np.arange(1, 7)
    w = 0.36
    axb.axhspan(
        50,
        150,
        color="#F6E3C5",
        alpha=0.8,
        label="50 to 150 Hz power-tool excitation band",
    )
    axb.axhspan(
        100,
        200,
        color="#D9EFE4",
        alpha=0.65,
        label="100 to 200 Hz robotic force-control band",
    )
    b1 = axb.bar(
        x - w / 2,
        f_open,
        width=w,
        color=BLUE,
        edgecolor="#1A1A18",
        lw=0.5,
        label="Open-Hand (Pose 1)",
    )
    b2 = axb.bar(
        x + w / 2,
        f_closed,
        width=w,
        color=VERMILION,
        edgecolor="#1A1A18",
        lw=0.5,
        label="Closed-Fist (Pose 3)",
    )
    for bars, vals in ((b1, f_open), (b2, f_closed)):
        for b, v in zip(bars, vals):
            axb.text(
                b.get_x() + b.get_width() / 2,
                v + 8,
                f"{v:.1f}",
                ha="center",
                va="bottom",
                fontsize=6.8,
                rotation=90,
            )
    axb.set_xticks(x)
    axb.set_xticklabels([f"Mode {i}" for i in x])
    axb.set_ylabel("Natural frequency (Hz)")
    axb.set_title(
        "Open-Hand (Pose 1) vs Closed-Fist (Pose 3) natural frequencies, wrist fixed"
    )
    axb.set_ylim(0, max(max(f_open), max(f_closed)) * 1.25)
    axb.grid(True, axis="y")
    axb.legend(loc="upper left", fontsize=7.6, ncol=2)

    # choose open modes 1,2 and closed modes with highest palm participation
    def palm_participation(d, idx):
        m = d["mode_metrics"][idx]
        cm = m["component_metrics"]
        palm = cm.get("palm_frame", {})
        return palm.get("rms", 0.0) / max(m.get("global_max_abs_disp", 1e-12), 1e-12)

    closed_order = sorted(range(6), key=lambda i: -palm_participation(d_closed, i))[:2]
    picks = [
        ("Open-Hand (Pose 1)", "modal_open_hand_pose1_medium", 0),
        ("Open-Hand (Pose 1)", "modal_open_hand_pose1_medium", 1),
        ("Closed-Fist (Pose 3)", "modal_closed_fist_pose3_medium", closed_order[0]),
        ("Closed-Fist (Pose 3)", "modal_closed_fist_pose3_medium", closed_order[1]),
    ]
    meshes = {
        "modal_open_hand_pose1_medium": "analysis/meshes/hand_pose1_open_medium.msh",
        "modal_closed_fist_pose3_medium": "analysis/meshes/hand_pose3_fist_medium.msh",
    }
    freqs = {
        "modal_open_hand_pose1_medium": f_open,
        "modal_closed_fist_pose3_medium": f_closed,
    }
    for col, (pose_label, prefix, midx) in enumerate(picks):
        ax = fig.add_subplot(gs[1, col])
        coords, tets = mt.parse_msh(ROOT / meshes[prefix])
        modes = read_modes_bin(prefix)
        phi = modes[midx]
        mag = np.linalg.norm(phi, axis=1)
        maxmag = float(np.max(mag))
        scale = 18.0 / max(maxmag, 1e-12)
        pts_def = coords + scale * phi
        comps = structural_comps(tets)
        tris = component_surface(coords, tets, comps, subdivide=False)
        sm = render_surface(
            ax,
            pts_def,
            tris,
            mag / maxmag,
            "viridis",
            vmin=0.0,
            vmax=1.0,
            azim=-55,
            elev=20,
            shade=False,
            alpha=0.92,
        )
        if "Closed" in pose_label:
            if midx == closed_order[0]:
                role = " (global palm bending)"
            elif midx == closed_order[1]:
                role = " (global palm torsion)"
            else:
                role = ""
        else:
            role = " (extended-finger bending)" if midx in (0, 1) else ""
        ax.set_title(
            f"{pose_label}\nMode {midx + 1}: {freqs[prefix][midx]:.1f} Hz{role}",
            fontsize=8.8,
        )
        ax.text(
            0.5,
            -0.01,
            "colour = normalized |phi|; deformation scaled to 18 mm",
            transform=ax.transAxes,
            ha="center",
            va="top",
            fontsize=6.4,
            color=SLATE,
        )
        add_cbar(
            fig,
            sm,
            ax,
            "Normalized |phi|",
            orientation="horizontal",
            fraction=0.05,
            pad=0.16,
            nticks=4,
        )
    fig.suptitle(
        "Rev D structural modal dynamics: Open-Hand (Pose 1) vs Closed-Fist (Pose 3)",
        fontsize=12.2,
        y=0.995,
    )
    fig.subplots_adjust(left=0.04, right=0.99, bottom=0.08, top=0.90)
    out = FIG / "09_open_vs_closed_modal_shapes.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 10 -------------------------
def fig10():
    ana = J("analytical_checks.json")
    labels = []
    safe_vals = []
    unit_notes = []
    for name, fn in SCENARIOS:
        d = pinky_governing() if name == "Pinky Ulnar Bin Catch (40 N)" else J(fn)
        fos = min(float(d["min_yield_fos_aluminum"]), float(d["min_yield_fos_steel"]))
        if "Valve Wrench Twist" in name:
            applied = float(d["load_info"]["target_torque_Nm"])
            safe = applied * fos / 2.0
            labels.append(name)
            safe_vals.append(safe)
            unit_notes.append(f"{safe:.2f} N*m")
        else:
            if "total_load_N" in d["load_info"]:
                applied = float(d["load_info"]["total_load_N"])
            elif "normal_force_per_pad_N" in d["load_info"]:
                applied = float(d["load_info"]["normal_force_per_pad_N"])
            else:
                applied = float(d["load_info"].get("load_N", 0.0))
            safe_N = applied * fos / 2.0
            safe_kg = safe_N / 9.81
            labels.append(name)
            safe_vals.append(safe_kg)
            unit_notes.append(f"{safe_kg:.1f} kg")
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15.2, 6.0))
    y = np.arange(len(labels))
    colors = [EMERALD if "Bar" in l or "Catch" in l else BLUE for l in labels]
    ax1.barh(y, safe_vals, color=colors, edgecolor="#1A1A18", lw=0.5, height=0.62)
    for yi, v, note in zip(y, safe_vals, unit_notes):
        ax1.text(
            v + max(safe_vals) * 0.015, yi, note, va="center", ha="left", fontsize=7.2
        )
    ax1.set_yticks(y)
    ax1.set_yticklabels(labels, fontsize=7.8)
    ax1.invert_yaxis()
    ax1.set_xlabel(
        "Maximum safe payload at FoS = 2.0 (kg equivalent; Valve Wrench Twist labeled N*m)"
    )
    ax1.set_title("(a) Maximum safe structural payload at FoS = 2.0")
    ax1.set_xlim(0, max(safe_vals) * 1.22)
    ax1.grid(True, axis="x")
    # two-hand bar hang annotation
    catch = J("dynamic_bar_catch_600N_weighted_medium.json")
    catch_fos = min(
        float(catch["min_yield_fos_aluminum"]), float(catch["min_yield_fos_steel"])
    )
    single_kg = 600.0 * catch_fos / 2.0 / 9.81
    ax1.text(
        0.98,
        0.03,
        f"Dynamic Bar Catch (600 N) single-hand capacity: {single_kg:.1f} kg\n"
        f"Two-hand bar hang capacity: {2 * single_kg:.1f} kg",
        transform=ax1.transAxes,
        ha="right",
        va="bottom",
        fontsize=7.8,
        bbox=dict(boxstyle="round,pad=0.3", fc="#F4F1E8", ec="#B8B0A0"),
    )

    # Panel (b): per-finger actuator demand
    demand = ana["per_finger_actuator_demand"]
    names_b = list(demand.keys())
    vals, cols, notes = [], [], []
    for name in names_b:
        per = demand[name]
        # choose governing finger by max force
        best = max(per.items(), key=lambda kv: kv[1].get("force_N", 0.0))
        f, v = best
        vals.append(float(v.get("force_N", 0.0)))
        mode = v.get("mode", "")
        cols.append(
            VERMILION if mode == "compression" else BLUE if mode == "tension" else SLATE
        )
        notes.append(f"{v.get('force_N', 0.0):.0f} N/finger")
    xb = np.arange(len(names_b))
    ax2.bar(xb, vals, color=cols, edgecolor="#1A1A18", lw=0.5, width=0.62)
    for xi, v, note in zip(xb, vals, notes):
        ax2.text(
            xi,
            v + max(vals) * 0.02,
            note,
            ha="center",
            va="bottom",
            fontsize=6.8,
            rotation=90,
        )
    ax2.set_xticks(xb)
    ax2.set_xticklabels(names_b, rotation=32, ha="right", fontsize=7.2)
    ax2.set_ylabel("Per-finger actuator force demand (N/finger)")
    ax2.set_title(
        "(b) Uniform per-finger actuator force demand\n(ideal-pin FBD where planar; tied-FEA horn reaction otherwise)"
    )
    ax2.set_ylim(0, max(vals) * 1.25 if max(vals) > 0 else 1.0)
    ax2.grid(True, axis="y")
    ax2.legend(
        handles=[
            Patch(facecolor=VERMILION, label="Compression"),
            Patch(facecolor=BLUE, label="Tension"),
            Patch(facecolor=SLATE, label="Non-planar / thumb path"),
        ],
        loc="upper left",
        fontsize=7.4,
    )
    fig.suptitle(
        "Rev D industrial capability envelope and uniform per-finger actuator demand",
        fontsize=12.0,
        y=0.985,
    )
    fig.subplots_adjust(left=0.17, right=0.99, bottom=0.27, top=0.86, wspace=0.28)
    out = FIG / "10_industrial_capability_envelope.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


def write_annotations():
    """Write the exact numbers printed on figures for parity verification."""
    ann = {"scenario_names": [s[0] for s in SCENARIOS], "regions": REGIONS}
    peaks = {}
    fos = {}
    for name, fn in SCENARIOS:
        d = pinky_governing() if name == "Pinky Ulnar Bin Catch (40 N)" else J(fn)
        peaks[name] = {
            "global_peak_elem_vm_MPa": round(float(d["global_peak_elem_vm_MPa"]), 2),
            "global_peak_nodal_vm_MPa": round(float(d["global_peak_nodal_vm_MPa"]), 2),
        }
        fos[name] = {
            "min_yield_fos_aluminum": round(float(d["min_yield_fos_aluminum"]), 2),
            "min_yield_fos_steel": round(float(d["min_yield_fos_steel"]), 2),
        }
    ann["peaks"] = peaks
    ann["safety_factors"] = fos
    ann["modal"] = {
        "open_hz": [round(float(x), 2) for x in J("modal_open_hand_pose1_medium.json")["frequencies_hz"]],
        "closed_hz": [round(float(x), 2) for x in J("modal_closed_fist_pose3_medium.json")["frequencies_hz"]],
    }
    ann["submodel"] = {
        "tension_600N_peak_vm_MPa": round(float(J("slotted_actuator_drive_tension_600N_medium.json")["global_peak_elem_vm_MPa"]), 2),
        "compression_250N_peak_vm_MPa": round(float(J("slotted_actuator_drive_compression_250N_medium.json")["global_peak_elem_vm_MPa"]), 2),
        "tension_slot_wall_MPa": round(float(J("slotted_actuator_drive_tension_600N_medium.json")["submodel_regions"]["barrel_palmar_slot_wall_peak_vm_MPa"]), 2),
        "tension_key_MPa": round(float(J("slotted_actuator_drive_tension_600N_medium.json")["submodel_regions"]["anti_rotation_key_peak_vm_MPa"]), 2),
        "compression_pushrod_MPa": round(float(J("slotted_actuator_drive_compression_250N_medium.json")["submodel_regions"]["hollow_pushrod_peak_vm_MPa"]), 2),
        "compression_clevis_MPa": round(float(J("slotted_actuator_drive_compression_250N_medium.json")["submodel_regions"]["clevis_ear_tearout_peak_vm_MPa"]), 2),
    }
    tw4 = J("valve_wrench_twist_4Nm_medium.json")
    tw5 = J("valve_wrench_twist_5Nm_medium.json")
    ann["twist"] = {
        "angle_4Nm_deg": round(float(tw4["wrench_twist_angle_deg"]), 4),
        "stiffness_4Nm_Nm_per_deg": round(float(tw4["wrench_torsional_stiffness_Nm_per_deg"]), 2),
        "angle_5Nm_deg": round(float(tw5["wrench_twist_angle_deg"]), 4),
        "stiffness_5Nm_Nm_per_deg": round(float(tw5["wrench_torsional_stiffness_Nm_per_deg"]), 2),
    }
    with open(RES / "figure_annotations.json", "w") as f:
        json.dump(ann, f, indent=2)


def main():
    apply_pub_style()
    fig01()
    fig02()
    fig03()
    fig04()
    fig05()
    fig06()
    fig07()
    fig08()
    fig09()
    fig10()
    write_annotations()


if __name__ == "__main__":
    main()
