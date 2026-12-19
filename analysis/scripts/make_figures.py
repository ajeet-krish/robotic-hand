#!/usr/bin/env python3
"""Generate the six publication figures from actual Tet10 exterior surface triangles."""

import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.colors as mcolors
from matplotlib.collections import PolyCollection, LineCollection
import numpy as np

import mesh_tools as mt

ROOT = Path(__file__).resolve().parents[2]
RES = ROOT / "analysis" / "results"
FIG = ROOT / "analysis" / "figures"
FIG.mkdir(parents=True, exist_ok=True)

BLUE = "#1B4965"
VERMILION = "#B83A2D"
SLATE = "#52524E"
EMERALD = "#1E6B52"
AMBER = "#B45309"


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


def load_json(name):
    with open(RES / name) as f:
        return json.load(f)


def read_results_bin(mesh_rel, prefix):
    coords, tets = mt.parse_msh(ROOT / mesh_rel)
    path = RES / (Path(prefix).name + "_results.bin")
    with open(path, "rb") as f:
        nm = np.fromfile(f, dtype=np.int32, count=2)
        n_nodes, n_tets = int(nm[0]), int(nm[1])
        disp = np.fromfile(f, dtype=np.float64, count=3 * n_nodes).reshape(n_nodes, 3)
        vm = np.fromfile(f, dtype=np.float64, count=n_nodes) / 1e6  # MPa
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


def component_surface(coords, tets, comps, subdivide=True):
    tris_list = []
    vals_src_ok = True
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
    face_mm=None,
):
    if subsample > 1:
        tris = tris[::subsample]
    cam = camera_project(pts, azim, elev)
    p0 = cam[tris[:, 0]]
    p1 = cam[tris[:, 1]]
    p2 = cam[tris[:, 2]]
    nvec = np.cross(p1 - p0, p2 - p0)
    nlen = np.linalg.norm(nvec, axis=1)
    # camera-space z component of normal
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
        linewidths=0.15,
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
    fig, sm, ax, label, orientation="vertical", fraction=0.045, pad=0.02, nticks=5
):
    cb = fig.colorbar(sm, ax=ax, orientation=orientation, fraction=fraction, pad=pad)
    cb.set_label(label, fontsize=8.5)
    cb.ax.tick_params(labelsize=7.5)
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



def render_wireframe(ax, pts, tris, azim, elev, color="#333333", alpha=0.35, lw=0.12):
    cam = camera_project(pts, azim, elev)
    edges = np.vstack([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [0, 2]]])
    # unique undirected edges
    es = np.sort(edges, axis=1)
    es = np.unique(es, axis=0)
    segs = cam[es][:, :, :2]
    lc = LineCollection(segs, colors=color, linewidths=lw, alpha=alpha)
    ax.add_collection(lc)
    U = cam[:, 0]; V = cam[:, 1]
    pad = 0.06 * max(np.ptp(U), np.ptp(V), 1e-6)
    xl = ax.get_xlim(); yl = ax.get_ylim()
    ax.set_xlim(min(xl[0], U.min() - pad), max(xl[1], U.max() + pad))
    ax.set_ylim(min(yl[0], V.min() - pad), max(yl[1], V.max() + pad))
    return lc

# ------------------------- Figure 01 -------------------------
def plot_component_fos():
    cases = {
        "Pinch (40 N)": load_json("caseA_pinch40_medium.json"),
        "Power Grasp (100 N)": load_json("caseB_grasp_medium.json"),
        "Lateral Impact (50 N)": load_json("caseC_lateral50_medium.json"),
    }

    def group_fos(cs, group):
        if group in cs:
            return cs[group]["min_yield_fos"], cs[group]["material"]
        if group == "linkage_bars":
            vals = [(v["min_yield_fos"], k) for k, v in cs.items() if "_link" in k]
            return min(vals, key=lambda x: x[0])[0], "Al 7075-T6"
        if group == "dowel_pins":
            vals = [(v["min_yield_fos"], k) for k, v in cs.items() if "_pins" in k]
            return min(vals, key=lambda x: x[0])[0], "17-4PH H900"
        raise KeyError(group)

    groups = [
        "palm_frame",
        "thumb_cmc_yoke",
        "index_proximal",
        "linkage_bars",
        "dowel_pins",
    ]
    labels = [
        "palm_frame",
        "thumb_cmc_yoke",
        "index_proximal",
        "linkage_bars",
        "dowel_pins",
    ]
    data = {
        c: [group_fos(d["component_stress"], g)[0] for g in groups]
        for c, d in cases.items()
    }
    colors = [BLUE, EMERALD, VERMILION]
    x = np.arange(len(groups))
    w = 0.25
    cap = 100.0
    fig, ax = plt.subplots(figsize=(9.6, 4.6))
    for i, (cname, vals) in enumerate(data.items()):
        shown = [min(v, cap) for v in vals]
        bars = ax.bar(
            x + (i - 1) * w,
            shown,
            width=w,
            color=colors[i],
            edgecolor="#1A1A18",
            linewidth=0.5,
            label=cname,
        )
        for j, (b, v, sv) in enumerate(zip(bars, vals, shown)):
            if v > cap:
                label = f">{cap:.0f} (12,688; unloaded)" if j == 1 else f">{cap:.0f} ({v:,.0f})"
                ax.text(
                    b.get_x() + b.get_width() + 0.03,
                    82.0,
                    label,
                    ha="left",
                    va="center",
                    fontsize=6.5,
                    color=SLATE,
                )
            else:
                ax.text(
                    b.get_x() + b.get_width() / 2,
                    sv * 1.12,
                    f"{v:.2f}",
                    ha="center",
                    va="bottom",
                    fontsize=6.7,
                    rotation=90,
                )
    ax.set_xticks(x)
    ax.set_xticklabels(labels, rotation=18, ha="right")
    ax.set_ylabel("Minimum yield factor of safety (Sy / sigma_vm, peak element)")
    ax.set_title(
        "Material-specific minimum yield factor of safety across structural load cases"
    )
    ax.set_yscale("log")
    ax.set_ylim(1.0, cap)
    ax.set_yticks([1, 2, 5, 10, 20, 50, 100])
    ax.set_yticklabels(["1", "2", "5", "10", "20", "50", "100"])
    ax.axhline(2.0, color=VERMILION, linestyle="--", linewidth=1.2,
               label="SF = 2.0 design target")
    ax.grid(True, axis="y", which="major")
    ax.legend(loc="upper right", ncol=1)
    fig.subplots_adjust(left=0.10, right=0.99, bottom=0.22, top=0.92)
    out = FIG / "01_component_safety_factors.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 02 -------------------------
def plot_joint_load_transfer():
    d = load_json("caseA_pinch40_medium.json")
    ana = load_json("analytical_checks.json")
    fbd = ana["index_4bar_fbd_40N"]["analytical"]

    def find_joint(pair):
        pair = set(pair)
        for j in d["pin_joint_reactions"]:
            if pair.issubset({c["component"] for c in j["contacts"]}):
                return j
        raise RuntimeError(f"joint not found {pair}")

    def pin_force(pair):
        j = find_joint(pair)
        return j["peak_reaction_N"], j

    def bearing(j, comps_filter=None):
        d_pin = 3.0
        cont = j["contacts"]
        if comps_filter is not None:
            cont = [c for c in cont if comps_filter(c)]
        spans = [
            c["contact_axial_span_mm"] for c in cont if c["contact_axial_span_mm"] > 0
        ]
        if not spans:
            return 0.0
        return j["peak_reaction_N"] / (d_pin * min(spans))

    index_pairs = {
        "DIP": ["index_middle", "index_distal"],
        "PIP": ["index_proximal", "index_middle"],
        "MCP": ["palm_frame", "index_proximal"],
        "Actuator Anchor": ["index_proximal", "actuator_1_rod"],
    }
    thumb_pairs = {
        "IP": ["thumb_distal", "thumb_proximal"],
        "CMC Flexion": ["thumb_cmc_yoke", "thumb_proximal"],
    }
    idx_labels = list(index_pairs)
    th_labels = list(thumb_pairs)
    fea_F_idx, fea_B_idx = [], []
    fbd_F_idx, fbd_B_idx = [], []
    fbd_map = {
        "DIP": "DIP_reaction_N",
        "PIP": "PIP_reaction_N",
        "MCP": "MCP_reaction_N",
        "Actuator Anchor": "actuator_pushrod_N",
    }
    for lab in idx_labels:
        F, j = pin_force(index_pairs[lab])
        fea_F_idx.append(F)
        fea_B_idx.append(bearing(j))
        Fa = fbd[fbd_map[lab]]
        fbd_F_idx.append(Fa)
        # use same effective aluminum bore span for analytical bearing comparison
        d_pin = 3.0
        spans = [
            c["contact_axial_span_mm"]
            for c in j["contacts"]
            if c["contact_axial_span_mm"] > 0
        ]
        t = min(spans) if spans else 0.0
        fbd_B_idx.append(Fa / (d_pin * t) if t > 0 else 0.0)
    fea_F_th, fea_B_th = [], []
    for lab in th_labels:
        F, j = pin_force(thumb_pairs[lab])
        fea_F_th.append(F)
        fea_B_th.append(bearing(j, lambda c: "thumb" in c["component"]))
    # CMC Mount locked housing to palm coupling
    lock = None
    for l in d.get("locked_coupling_reactions", []):
        if (
            l["slave_component"] == "thumb_cmc_housing"
            and l["master_component"] == "palm_frame"
        ):
            lock = l
    cmc_force = lock["magnitude_N"] if lock else 0.0
    # effective locked mount pressure, housing diameter 20 mm x 14 mm length
    cmc_bearing = cmc_force / (20.0 * 14.0) if cmc_force > 0 else 0.0

    labels = idx_labels + th_labels + ["CMC Mount"]
    fea_F = fea_F_idx + fea_F_th + [cmc_force]
    fea_B = fea_B_idx + fea_B_th + [cmc_bearing]
    ana_F = fbd_F_idx + [np.nan] * 3
    ana_B = fbd_B_idx + [np.nan] * 3
    x = np.arange(len(labels))
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.4, 4.8))
    w = 0.38
    ax1.bar(
        x - w / 2,
        fea_F,
        width=w,
        color=BLUE,
        edgecolor="#1A1A18",
        linewidth=0.5,
        label="FEA reaction",
    )
    ax1.bar(
        x + w / 2,
        ana_F,
        width=w,
        color=VERMILION,
        edgecolor="#1A1A18",
        linewidth=0.5,
        label="Analytical FBD (index)",
    )
    ax1.axvline(3.5, color=SLATE, linestyle=":", linewidth=0.9)
    for xi, v in zip(x, fea_F):
        ax1.text(
            xi - w / 2,
            v + 2.0,
            f"{v:.1f}",
            ha="center",
            va="bottom",
            fontsize=6.6,
            rotation=90,
        )
    for xi, v in zip(x[:4], ana_F[:4]):
        ax1.text(
            xi + w / 2,
            v + 2.0,
            f"{v:.1f}",
            ha="center",
            va="bottom",
            fontsize=6.6,
            rotation=90,
            color=VERMILION,
        )
    ax1.set_xticks(x)
    ax1.set_xticklabels(labels, rotation=20, ha="right")
    ax1.set_ylabel("Peak joint reaction force (N)")
    ax1.set_title("(a) Joint reaction forces, index and thumb chains (40 N pinch)")
    ax1.grid(True, axis="y")
    ax1.legend(loc="upper right")
    ax1.set_ylim(0, max(np.nanmax(fea_F), np.nanmax(ana_F)) * 1.26)

    ax2.bar(
        x - w / 2,
        fea_B,
        width=w,
        color=BLUE,
        edgecolor="#1A1A18",
        linewidth=0.5,
        label="FEA bore bearing",
    )
    ax2.bar(
        x + w / 2,
        ana_B,
        width=w,
        color=VERMILION,
        edgecolor="#1A1A18",
        linewidth=0.5,
        label="Analytical FBD bearing",
    )
    ax2.axvline(3.5, color=SLATE, linestyle=":", linewidth=0.9)
    for xi, v in zip(x, fea_B):
        ax2.text(
            xi - w / 2,
            v + max(fea_B) * 0.02,
            f"{v:.2f}",
            ha="center",
            va="bottom",
            fontsize=6.6,
            rotation=90,
        )
    for xi, v in zip(x[:4], ana_B[:4]):
        ax2.text(
            xi + w / 2,
            v + max(np.nanmax(fea_B), np.nanmax(ana_B)) * 0.02,
            f"{v:.1f}",
            ha="center",
            va="bottom",
            fontsize=6.4,
            rotation=90,
            color=VERMILION,
        )
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels, rotation=20, ha="right")
    ax2.set_ylabel("Bore bearing stress (MPa)")
    ax2.set_title("(b) Aluminum bore bearing stress, F / (d t), 40 N pinch")
    ax2.grid(True, axis="y")
    ax2.legend(loc="upper right")
    ax2.text(
        0.985,
        0.72,
        "CMC Mount: locked housing-palm tie\n(effective D x L = 20 x 14 mm)",
        transform=ax2.transAxes,
        ha="right",
        va="top",
        fontsize=6.6,
        color=SLATE,
    )
    ax2.set_ylim(0, max(np.nanmax(fea_B), np.nanmax(ana_B)) * 1.28)
    fig.subplots_adjust(left=0.07, right=0.99, bottom=0.24, top=0.90, wspace=0.28)
    out = FIG / "02_joint_load_transfer.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 03 -------------------------
def plot_stiffness_curves():
    a20 = load_json("caseA_pinch20_medium.json")["deflections"]["index_pad"]
    a40 = load_json("caseA_pinch40_medium.json")["deflections"]["index_pad"]
    c30 = load_json("caseC_lateral30_medium.json")["deflections"]["index_fingertip"]
    c50 = load_json("caseC_lateral50_medium.json")["deflections"]["index_fingertip"]
    F = np.linspace(0, 50, 51)
    slope_p = a40["normal_deflection_mm"] / 40.0
    slope_l = c50["lateral_deflection_mm"] / 50.0
    fig, ax = plt.subplots(figsize=(7.2, 4.7))
    ax.plot(
        F,
        slope_p * F,
        "-",
        color=BLUE,
        linewidth=2.0,
        label="Pose 2 normal pinch (index pad)",
    )
    ax.plot(
        [20, 40],
        [a20["normal_deflection_mm"], a40["normal_deflection_mm"]],
        "o",
        color=BLUE,
        markersize=6,
        markeredgecolor="#1A1A18",
    )
    ax.plot(
        F,
        slope_l * F,
        "--",
        color=VERMILION,
        linewidth=2.0,
        label="Pose 1 lateral impact (index tip)",
    )
    ax.plot(
        [30, 50],
        [c30["lateral_deflection_mm"], c50["lateral_deflection_mm"]],
        "s",
        color=VERMILION,
        markersize=6,
        markeredgecolor="#1A1A18",
    )
    ax.annotate(
        f"Normal pinch compliance = {slope_p * 1e3:.3f} um/N\n40 N: {a40['normal_deflection_mm']:.4f} mm",
        xy=(40, a40["normal_deflection_mm"]),
        xytext=(26, 0.20),
        fontsize=8,
        color=BLUE,
        arrowprops=dict(arrowstyle="->", color=BLUE, lw=0.9),
        bbox=dict(boxstyle="round,pad=0.3", fc="#F4F8FB", ec=BLUE, lw=0.6),
    )
    ax.annotate(
        f"Lateral compliance = {slope_l * 1e3:.2f} um/N\n50 N: {c50['lateral_deflection_mm']:.4f} mm",
        xy=(50, c50["lateral_deflection_mm"]),
        xytext=(24, 0.78),
        fontsize=8,
        color=VERMILION,
        arrowprops=dict(arrowstyle="->", color=VERMILION, lw=0.9),
        bbox=dict(boxstyle="round,pad=0.3", fc="#FBF4F2", ec=VERMILION, lw=0.6),
    )
    ax.set_xlabel("Applied load (N)")
    ax.set_ylabel("Index fingertip / pad deflection (mm)")
    ax.set_title("Linear-elastic stiffness compliance curves, 0 to 50 N")
    ax.set_xlim(0, 52)
    ax.set_ylim(0, 0.85)
    ax.grid(True)
    ax.legend(loc="upper left")
    fig.subplots_adjust(left=0.11, right=0.98, bottom=0.15, top=0.90)
    out = FIG / "03_stiffness_compliance_curves.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 04 -------------------------
def plot_palm_cmc_contours():
    pinch = load_json("caseA_pinch40_medium.json")
    grasp = load_json("caseB_grasp_medium.json")
    poses = [
        ("40 N Pinch (Pose 2)", "analysis/meshes/hand_pose2_pinch_medium.msh",
         "caseA_pinch40_medium", pinch),
        ("100 N Power Grasp (Pose 3)", "analysis/meshes/hand_pose3_grasp_medium.msh",
         "caseB_grasp_medium", grasp),
    ]
    fig, axes = plt.subplots(2, 3, figsize=(14.2, 9.0))
    for row, (label, mesh_rel, prefix, meta) in enumerate(poses):
        coords, tets, disp, vm = read_results_bin(mesh_rel, prefix)
        # palm full and zoom share the palm stress scale
        tris = component_surface(coords, tets, ["palm_frame"], subdivide=True)
        palm_nodes = np.unique(tets["palm_frame"])
        palm_vmax = float(np.max(vm[palm_nodes])) * 1.05
        sm1 = render_surface(axes[row, 0], coords, tris, vm, "turbo",
                             vmin=0.0, vmax=palm_vmax, azim=-62, elev=20)
        axes[row, 0].set_title(f"{label}\npalm_frame exterior von Mises", fontsize=9.5)
        # zoom on palmar-radial CMC boss junction and wrist root
        pts_ok = coords[tris].mean(axis=1)
        mask = ((pts_ok[:, 0] < -8.0) & (pts_ok[:, 0] > -58.0) &
                (pts_ok[:, 2] < 46.0) & (pts_ok[:, 2] > -2.0))
        triz = tris[mask]
        render_surface(axes[row, 1], coords, triz, vm, "turbo",
                       vmin=0.0, vmax=palm_vmax, azim=-78, elev=14)
        axes[row, 1].set_title(f"{label}\nCMC boss junction and wrist root (zoom)", fontsize=9.5)
        # yoke with its own stress scale
        trisy = component_surface(coords, tets, ["thumb_cmc_yoke"], subdivide=True)
        yoke_nodes = np.unique(tets["thumb_cmc_yoke"])
        yoke_vmax = float(np.max(vm[yoke_nodes])) * 1.05
        sm3 = render_surface(axes[row, 2], coords, trisy, vm, "turbo",
                             vmin=0.0, vmax=yoke_vmax, azim=-52, elev=24)
        axes[row, 2].set_title(f"{label}\nthumb_cmc_yoke exterior von Mises", fontsize=9.5)
        for col, ax in enumerate(axes[row]):
            comp = ["palm_frame", "palm_frame", "thumb_cmc_yoke"][col]
            cpeak = meta["component_stress"][comp]
            caption = (
                f"{comp}: integration-point peak {cpeak['peak_elem_vm_MPa']:.1f} MPa, "
                f"nodal-averaged peak {cpeak['peak_nodal_vm_MPa']:.1f} MPa"
            )
            if col == 1:
                caption += "\nsame color scale as left panel"
            ax.text(0.5, -0.02, caption,
                    transform=ax.transAxes, ha="center", va="top", fontsize=7.0, color=SLATE)
        add_cbar(fig, sm1, axes[row, 0], "palm_frame von Mises (MPa)",
                 orientation="horizontal", fraction=0.05, pad=0.12)
        add_cbar(fig, sm3, axes[row, 2], "thumb_cmc_yoke von Mises (MPa)",
                 orientation="horizontal", fraction=0.05, pad=0.12)
    fig.suptitle("Palm and CMC yoke exterior surface von Mises contours: 40 N pinch and 100 N grasp",
                 fontsize=12, y=0.995)
    fig.subplots_adjust(left=0.02, right=0.98, bottom=0.11, top=0.93, hspace=0.46, wspace=0.18)
    out = FIG / "04_palm_cmc_stress_contours.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 05 -------------------------
def plot_lateral_and_deflection():
    coords1, tets1, disp1, vm1 = read_results_bin(
        "analysis/meshes/hand_pose1_open_medium.msh", "caseC_lateral50_medium")
    tris = component_surface(coords1, tets1, ["index_proximal"], subdivide=True)
    meta1 = load_json("caseC_lateral50_medium.json")
    cpeak = meta1["component_stress"]["index_proximal"]
    fig = plt.figure(figsize=(17.2, 5.8))
    gs = fig.add_gridspec(1, 3, width_ratios=[1.05, 1.0, 1.0], wspace=0.12)
    ax0 = fig.add_subplot(gs[0, 0])
    sm = render_surface(ax0, coords1, tris, vm1, "turbo", vmin=0.0,
                        vmax=cpeak["peak_nodal_vm_MPa"] * 1.05, azim=-58, elev=22)
    ax0.set_title("Index MCP clevis (index_proximal), 50 N impact\nexterior surface von Mises",
                  fontsize=9.2)
    ax0.text(0.5, -0.01,
             f"integration-point peak {cpeak['peak_elem_vm_MPa']:.1f} MPa, "
             f"nodal-averaged {cpeak['peak_nodal_vm_MPa']:.1f} MPa",
             transform=ax0.transAxes, ha="center", va="top", fontsize=7.0, color=SLATE)
    add_cbar(fig, sm, ax0, "von Mises (MPa)", orientation="horizontal",
             fraction=0.05, pad=0.20, nticks=4)

    overlay_specs = [
        (gs[0, 1], "analysis/meshes/hand_pose2_pinch_medium.msh",
         "caseA_pinch40_medium", "Pose 2, 40 N pinch", 55.0, 0, 10,
         "caseA_pinch40_medium.json"),
        (gs[0, 2], "analysis/meshes/hand_pose1_open_medium.msh",
         "caseC_lateral50_medium", "Pose 1, 50 N lateral impact", 28.0, -90, 10,
         "caseC_lateral50_medium.json"),
    ]
    for gsx, mesh_rel, prefix, title, scale, azim, elev, jname in overlay_specs:
        ax = fig.add_subplot(gsx)
        coords, tets, disp, vm = read_results_bin(mesh_rel, prefix)
        comps = [k for k in tets if "_pins" not in k and not k.endswith("_pad")]
        tris_all = component_surface(coords, tets, comps, subdivide=False)
        mag_mm = np.linalg.norm(disp, axis=1) * 1000.0
        # deflected surface colored by displacement magnitude (mm)
        pts_def = coords + scale * disp * 1000.0
        smd = render_surface(ax, pts_def, tris_all, mag_mm, "viridis",
                             azim=azim, elev=elev, shade=False, alpha=0.90)
        # undeformed wireframe overlay for visual comparison
        render_wireframe(ax, coords, tris_all, azim, elev, color="#2A2A2A",
                         alpha=0.32, lw=0.10)
        meta = load_json(jname)
        ax.set_title(f"{title}: undeformed vs deflected ({scale:.0f}x)\n"
                     f"max displacement {meta['max_displacement_mm']:.3f} mm",
                     fontsize=9.0)
        ax.text(0.5, -0.01, "wireframe = undeformed, colour = deflected deformation magnitude",
                transform=ax.transAxes, ha="center", va="top", fontsize=6.8, color=SLATE)
        add_cbar(fig, smd, ax, "Displacement (mm)", orientation="horizontal",
                 fraction=0.05, pad=0.20, nticks=4)
    out = FIG / "05_lateral_impact_and_deflection.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 06 -------------------------
def plot_modal():
    d = load_json("caseD_modal_medium.json")
    freqs = d["frequencies_hz"]
    modes = read_modes_bin("caseD_modal_medium")
    coords, tets = mt.parse_msh(ROOT / "analysis/meshes/hand_pose1_open_medium.msh")
    comps = [k for k in tets if "_pins" not in k and not k.endswith("_pad")]
    tris_all = component_surface(coords, tets, comps, subdivide=False)
    fig = plt.figure(figsize=(16.6, 4.6))
    gs = fig.add_gridspec(1, 4, width_ratios=[1.25, 1.0, 1.0, 1.0], wspace=0.08)
    axb = fig.add_subplot(gs[0, 0])
    x = np.arange(1, 7)
    axb.axhspan(
        100, 200, color="#D9EFE4", alpha=0.9, label="100 to 200 Hz control band"
    )
    bars = axb.bar(x, freqs, color=BLUE, edgecolor="#1A1A18", linewidth=0.5, width=0.62)
    for b, f in zip(bars, freqs):
        axb.text(
            b.get_x() + b.get_width() / 2,
            f + 6,
            f"{f:.1f}",
            ha="center",
            va="bottom",
            fontsize=7.4,
            rotation=90,
        )
    axb.set_xticks(x)
    axb.set_xticklabels([f"Mode {i}" for i in x])
    axb.set_ylabel("Natural frequency (Hz)")
    axb.set_title(
        "First six natural frequencies\n(wrist flange fixed, full assembly mass)"
    )
    axb.set_ylim(0, max(freqs) * 1.24)
    axb.grid(True, axis="y")
    axb.legend(loc="upper left")
    for i in range(3):
        ax = fig.add_subplot(gs[0, i + 1])
        phi = modes[i]
        mag = np.linalg.norm(phi, axis=1)
        maxmag = float(np.max(mag))
        scale = 16.0 / max(maxmag, 1e-12)  # deformation target 16 mm
        pts_def = coords + scale * phi
        mag_norm = mag / maxmag
        sm = render_surface(
            ax,
            pts_def,
            tris_all,
            mag_norm,
            "viridis",
            vmin=0.0,
            vmax=1.0,
            azim=-55,
            elev=22,
            shade=False,
            alpha=0.92,
        )
        ax.set_title(
            f"Mode {i + 1}: {freqs[i]:.1f} Hz\ndeformed exterior surface contour",
            fontsize=9.2,
        )
        ax.text(
            0.5,
            -0.01,
            "colour = normalized |phi|, deformation scaled to 16 mm",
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
            "Normalized |phi|",
            orientation="horizontal",
            fraction=0.05,
            pad=0.13,
        )
    fig.suptitle(
        "Structural modal spectrum and smooth deformed mode shape contours",
        fontsize=12,
        y=1.0,
    )
    fig.subplots_adjust(left=0.045, right=0.99, bottom=0.17, top=0.86)
    out = FIG / "06_modal_spectrum_and_shapes.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


def main():
    apply_pub_style()
    plot_component_fos()
    plot_joint_load_transfer()
    plot_stiffness_curves()
    plot_palm_cmc_contours()
    plot_lateral_and_deflection()
    plot_modal()


if __name__ == "__main__":
    main()
