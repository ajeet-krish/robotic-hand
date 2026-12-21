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
        "A: Pinch (40 N)": load_json("caseA_pinch40_medium.json"),
        "B: Grasp (100 N)": load_json("caseB_grasp_medium.json"),
        "C: Lateral (50 N)": load_json("caseC_lateral50_medium.json"),
        "E1: Tray (50 N)": load_json("caseE1_tray50_medium.json"),
        "E2: Snag (40 N)": load_json("caseE2_snag40_medium.json"),
        "F: Bag (150 N)": load_json("caseF_bag150_medium.json"),
        "G: Twist (3.5 Nm)": load_json("caseG_twist35_medium.json"),
        "H1: Poke (40 N)": load_json("caseH1_poke40_medium.json"),
        "H2: Key (30 N)": load_json("caseH2_key30_medium.json"),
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
        "palm_frame\n(Al 7075)",
        "thumb_cmc_yoke\n(Al 7075)",
        "index_proximal\n(Al 7075)",
        "linkage_bars\n(Al 7075)",
        "dowel_pins\n(17-4PH)",
    ]
    data = {
        c: [group_fos(d["component_stress"], g)[0] for g in groups]
        for c, d in cases.items()
    }
    colors = [
        "#1B4965", "#1E6B52", "#B83A2D", "#5B8E7D",
        "#D97706", "#2563EB", "#7C3AED", "#64748B", "#0D9488"
    ]
    x = np.arange(len(groups))
    n_c = len(cases)
    w = 0.088
    cap = 100.0
    fig, ax = plt.subplots(figsize=(13.2, 5.2))
    for i, (cname, vals) in enumerate(data.items()):
        shown = [min(v, cap) for v in vals]
        offset = (i - (n_c - 1) / 2.0) * w
        bars = ax.bar(
            x + offset,
            shown,
            width=w * 0.92,
            color=colors[i],
            edgecolor="#1A1A18",
            linewidth=0.4,
            label=cname,
        )
        for b, v, sv in zip(bars, vals, shown):
            if v > cap:
                ax.text(
                    b.get_x() + b.get_width() / 2,
                    92.0,
                    ">100 (unloaded)",
                    ha="center",
                    va="top",
                    fontsize=5.3,
                    rotation=90,
                    color="#FFFFFF",
                    fontweight="semibold",
                )
            else:
                ax.text(
                    b.get_x() + b.get_width() / 2,
                    sv * 1.08,
                    f"{v:.2f}",
                    ha="center",
                    va="bottom",
                    fontsize=5.5,
                    rotation=90,
                )
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel("Minimum yield factor of safety (Sy / sigma_vm, peak element)")
    ax.set_title(
        "Material-specific minimum yield factor of safety across Rev C load matrix (Cases A-H)",
        pad=42,
    )
    ax.set_yscale("log")
    ax.set_ylim(1.0, cap)
    ax.set_yticks([1, 2, 5, 10, 20, 50, 100])
    ax.set_yticklabels(["1", "2", "5", "10", "20", "50", "100"])
    ax.axhline(2.0, color=VERMILION, linestyle="--", linewidth=1.3,
               label="SF = 2.0 design target")
    ax.grid(True, axis="y", which="major")
    ax.legend(
        loc="lower center",
        bbox_to_anchor=(0.5, 1.01),
        ncol=5,
        fontsize=7.2,
    )
    fig.subplots_adjust(left=0.07, right=0.99, bottom=0.14, top=0.82)
    out = FIG / "01_component_safety_factors.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 02 -------------------------
def plot_joint_load_transfer():
    ana = load_json("analytical_checks.json")
    specs = [
        ("Pinch (40 N)", "caseA_40N", "index_4bar_fbd_40N", BLUE),
        ("Back Snag (40 N)", "caseE2_40N", "index_4bar_fbd_E2_40N", VERMILION),
        ("Bag Hook (150 N)", "caseF_150N", "index_4bar_fbd_F_150N", EMERALD),
    ]
    joints = ["DIP", "PIP", "MCP", "Actuator_Anchor"]
    jlabels = ["DIP", "PIP", "MCP", "Actuator\nAnchor"]
    x = np.arange(len(joints))
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.6, 5.2))
    w = 0.13
    max_f = 0.0
    max_b = 0.0
    for idx, (title, bear_key, fbd_key, col) in enumerate(specs):
        chk = ana["pin_and_bearing_checks"][bear_key]
        fbd = ana[fbd_key]["analytical"]
        fea_f = [chk[j]["reaction_N"] for j in joints]
        fbd_f = [fbd["DIP_reaction_N"], fbd["PIP_reaction_N"], fbd["MCP_reaction_N"], fbd["actuator_pushrod_N"]]
        fea_b = [chk[j]["bore_bearing_MPa"] or 0.0 for j in joints]
        fbd_b = [
            (fb / (3.0 * chk[j]["aluminum_contact_span_mm"])) if chk[j]["aluminum_contact_span_mm"] > 0 else 0.0
            for j, fb in zip(joints, fbd_f)
        ]
        max_f = max(max_f, max(fea_f), max(fbd_f))
        max_b = max(max_b, max(fea_b), max(fbd_b))
        off_fea = (2 * idx - 2.5) * w
        off_fbd = (2 * idx - 1.5) * w
        ax1.bar(x + off_fea, fea_f, width=w * 0.92, color=col, edgecolor="#1A1A18", lw=0.4,
                label=f"{title} FEA")
        ax1.bar(x + off_fbd, fbd_f, width=w * 0.92, color=col, alpha=0.42, hatch="//",
                edgecolor="#1A1A18", lw=0.4, label=f"{title} FBD ({fbd['actuator_mode']})")
        ax2.bar(x + off_fea, fea_b, width=w * 0.92, color=col, edgecolor="#1A1A18", lw=0.4,
                label=f"{title} FEA")
        ax2.bar(x + off_fbd, fbd_b, width=w * 0.92, color=col, alpha=0.42, hatch="//",
                edgecolor="#1A1A18", lw=0.4, label=f"{title} FBD")
        for xi, vf, va in zip(x, fea_f, fbd_f):
            ax1.text(xi + off_fea, vf + 6, f"{vf:.0f}", ha="center", va="bottom", fontsize=5.6, rotation=90)
            ax1.text(xi + off_fbd, va + 6, f"{va:.0f}", ha="center", va="bottom", fontsize=5.6, rotation=90, color=col)
        for xi, bf, ba in zip(x, fea_b, fbd_b):
            ax2.text(xi + off_fea, bf + 1.5, f"{bf:.0f}", ha="center", va="bottom", fontsize=5.6, rotation=90)
            ax2.text(xi + off_fbd, ba + 1.5, f"{ba:.0f}", ha="center", va="bottom", fontsize=5.6, rotation=90, color=col)

    ax1.set_xticks(x)
    ax1.set_xticklabels(jlabels)
    ax1.set_ylabel("Joint reaction / actuator force (N)")
    ax1.set_title("(a) Tied FEA vs. ideal-pin 9x9 FBD joint forces")
    ax1.set_ylim(0, max_f * 1.24)
    ax1.grid(True, axis="y")
    ax1.legend(loc="upper left", ncol=2, fontsize=6.6)

    ax2.set_xticks(x)
    ax2.set_xticklabels(jlabels)
    ax2.set_ylabel("Aluminum bore bearing stress F / (d t) (MPa)")
    ax2.set_title("(b) Bore bearing stress across Pinch, Snag, and Bag Hook")
    ax2.set_ylim(0, max_b * 1.24)
    ax2.grid(True, axis="y")
    ax2.legend(loc="upper left", ncol=2, fontsize=6.6)

    fig.suptitle("Index 4-bar joint load transfer: Pinch (40 N), Backwards Snag (40 N), and Bag Hook (150 N)", fontsize=11.5, y=0.98)
    fig.subplots_adjust(left=0.06, right=0.99, bottom=0.14, top=0.86, wspace=0.22)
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
    e25 = load_json("caseE2_snag25_medium.json")["deflections"]["index_fingertip"]
    e40 = load_json("caseE2_snag40_medium.json")["deflections"]["index_fingertip"]
    h40 = load_json("caseH1_poke40_medium.json")["deflections"]["index_fingertip"]

    F = np.linspace(0, 50, 51)
    slope_p = a40["normal_deflection_mm"] / 40.0
    slope_l = c50["lateral_deflection_mm"] / 50.0
    slope_e = e40["deflection_along_load_mm"] / 40.0
    slope_h = h40["deflection_along_load_mm"] / 40.0

    fig, ax = plt.subplots(figsize=(8.2, 5.0))
    ax.plot(F, slope_l * F, "--", color=VERMILION, lw=2.0, label=f"Case C: Lateral impact (+X) [{slope_l*1e3:.2f} um/N]")
    ax.plot([30, 50], [c30["lateral_deflection_mm"], c50["lateral_deflection_mm"]], "s", color=VERMILION, ms=6, mec="#1A1A18")

    ax.plot(F, slope_e * F, "-.", color=AMBER, lw=2.0, label=f"Case E2: Backwards flexion (-Y) [{slope_e*1e3:.2f} um/N]")
    ax.plot([25, 40], [e25["deflection_along_load_mm"], e40["deflection_along_load_mm"]], "^", color=AMBER, ms=6.5, mec="#1A1A18")

    ax.plot(F, slope_p * F, "-", color=BLUE, lw=2.0, label=f"Case A: Normal pinch [{slope_p*1e3:.2f} um/N]")
    ax.plot([20, 40], [a20["normal_deflection_mm"], a40["normal_deflection_mm"]], "o", color=BLUE, ms=6, mec="#1A1A18")

    ax.plot(F, slope_h * F, ":", color=EMERALD, lw=2.0, label=f"Case H1: Axial poke (-Z) [{slope_h*1e3:.2f} um/N]")
    ax.plot([40], [h40["deflection_along_load_mm"]], "D", color=EMERALD, ms=6, mec="#1A1A18")

    ax.set_xlabel("Applied load (N)")
    ax.set_ylabel("Index fingertip / pad deflection (mm)")
    ax.set_title("Linear-elastic stiffness compliance curves across directional load paths (0 to 50 N)")
    ax.set_xlim(0, 56)
    ax.set_ylim(0, max(c50["lateral_deflection_mm"], e40["deflection_along_load_mm"]) * 1.15)
    ax.grid(True)
    ax.legend(loc="upper left", fontsize=8.0)
    fig.subplots_adjust(left=0.10, right=0.98, bottom=0.14, top=0.90)
    out = FIG / "03_stiffness_compliance_curves.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 04 -------------------------
def plot_palm_cmc_contours():
    pinch = load_json("caseA_pinch40_medium.json")
    bag = load_json("caseF_bag150_medium.json")
    twist = load_json("caseG_twist35_medium.json")
    poses = [
        ("Case A: 40 N Pinch (Pose 2)", "analysis/meshes/hand_pose2_pinch_medium.msh",
         "caseA_pinch40_medium", pinch),
        ("Case F: 150 N Bag Hook (Pose 3)", "analysis/meshes/hand_pose3_grasp_medium.msh",
         "caseF_bag150_medium", bag),
        ("Case G: 3.5 N*m Jar Twist (Pose 3)", "analysis/meshes/hand_pose3_grasp_medium.msh",
         "caseG_twist35_medium", twist),
    ]
    fig, axes = plt.subplots(3, 3, figsize=(14.4, 12.6))
    for row, (label, mesh_rel, prefix, meta) in enumerate(poses):
        coords, tets, disp, vm = read_results_bin(mesh_rel, prefix)
        tris = component_surface(coords, tets, ["palm_frame"], subdivide=True)
        palm_nodes = np.unique(tets["palm_frame"])
        palm_vmax = float(np.max(vm[palm_nodes])) * 1.05
        sm1 = render_surface(axes[row, 0], coords, tris, vm, "turbo",
                             vmin=0.0, vmax=palm_vmax, azim=-62, elev=20)
        axes[row, 0].set_title(f"{label}\npalm_frame exterior von Mises", fontsize=9.2)
        pts_ok = coords[tris].mean(axis=1)
        if row == 1:
            # Zoom on dorsal bridge + stepped MCP pedestals (z > 50 mm)
            mask = (pts_ok[:, 2] > 50.0) & (pts_ok[:, 2] < 96.0)
            z_title = "Dorsal bridge & MCP pedestals (zoom)"
            az_z, el_z = -125, 20
        else:
            mask = ((pts_ok[:, 0] < -8.0) & (pts_ok[:, 0] > -58.0) &
                    (pts_ok[:, 2] < 48.0) & (pts_ok[:, 2] > -2.0))
            z_title = "CMC boss junction & wrist root (zoom)"
            az_z, el_z = -78, 14
        triz = tris[mask]
        render_surface(axes[row, 1], coords, triz, vm, "turbo",
                       vmin=0.0, vmax=palm_vmax, azim=az_z, elev=el_z)
        axes[row, 1].set_title(f"{label}\n{z_title}", fontsize=9.2)
        if row == 1:
            # Swap Row 2 Right to Case B (100 N Power Grasp) so all 3 yoke panels show active stress
            y_coords, y_tets, _, y_vm = read_results_bin("analysis/meshes/hand_pose3_grasp_medium.msh", "caseB_grasp_medium")
            y_meta = load_json("caseB_grasp_medium.json")
            y_label = "Case B: 100 N Power Grasp (Pose 3)"
        else:
            y_coords, y_tets, y_vm, y_meta, y_label = coords, tets, vm, meta, label
        trisy = component_surface(y_coords, y_tets, ["thumb_cmc_yoke"], subdivide=True)
        yoke_nodes = np.unique(y_tets["thumb_cmc_yoke"])
        yoke_vmax = max(float(np.max(y_vm[yoke_nodes])) * 1.05, 1.0)
        sm3 = render_surface(axes[row, 2], y_coords, trisy, y_vm, "turbo",
                             vmin=0.0, vmax=yoke_vmax, azim=-52, elev=24)
        axes[row, 2].set_title(f"{y_label}\nthumb_cmc_yoke exterior von Mises", fontsize=9.2)
        for col, ax in enumerate(axes[row]):
            comp = ["palm_frame", "palm_frame", "thumb_cmc_yoke"][col]
            cpeak = (y_meta if col == 2 else meta)["component_stress"][comp]
            caption = (
                f"{comp}: integration-point peak {cpeak['peak_elem_vm_MPa']:.1f} MPa, "
                f"nodal-averaged {cpeak['peak_nodal_vm_MPa']:.1f} MPa"
            )
            if col == 1:
                caption += "\nsame color scale as left panel"
            ax.text(0.5, -0.02, caption,
                    transform=ax.transAxes, ha="center", va="top", fontsize=6.8, color=SLATE)
        add_cbar(fig, sm1, axes[row, 0], "palm_frame von Mises (MPa)",
                 orientation="horizontal", fraction=0.05, pad=0.13)
        add_cbar(fig, sm3, axes[row, 2], "thumb_cmc_yoke von Mises (MPa)",
                 orientation="horizontal", fraction=0.05, pad=0.13)
    fig.suptitle("Rev C dorsal-bridge palm_frame and CMC yoke exterior von Mises contours (Cases A, F, G)",
                 fontsize=12, y=0.992)
    fig.subplots_adjust(left=0.02, right=0.98, bottom=0.08, top=0.94, hspace=0.48, wspace=0.18)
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
    fig = plt.figure(figsize=(18.4, 5.6))
    gs = fig.add_gridspec(1, 4, width_ratios=[1.05, 1.0, 1.0, 1.0], wspace=0.10)
    ax0 = fig.add_subplot(gs[0, 0])
    sm = render_surface(ax0, coords1, tris, vm1, "turbo", vmin=0.0,
                        vmax=cpeak["peak_nodal_vm_MPa"] * 1.05, azim=-58, elev=22)
    ax0.set_title("Index MCP clevis (50 N lateral)\nexterior surface von Mises",
                  fontsize=9.0)
    ax0.text(0.5, -0.01,
             f"integ. peak {cpeak['peak_elem_vm_MPa']:.1f} MPa, "
             f"nodal {cpeak['peak_nodal_vm_MPa']:.1f} MPa",
             transform=ax0.transAxes, ha="center", va="top", fontsize=6.8, color=SLATE)
    add_cbar(fig, sm, ax0, "von Mises (MPa)", orientation="horizontal",
             fraction=0.05, pad=0.18, nticks=4)

    overlay_specs = [
        (gs[0, 1], "analysis/meshes/hand_pose2_pinch_medium.msh",
         "caseA_pinch40_medium", "Case A: 40 N pinch", 55.0, 0, 10,
         "caseA_pinch40_medium.json"),
        (gs[0, 2], "analysis/meshes/hand_pose1_open_medium.msh",
         "caseC_lateral50_medium", "Case C: 50 N lateral", 22.0, -90, 10,
         "caseC_lateral50_medium.json"),
        (gs[0, 3], "analysis/meshes/hand_pose1_open_medium.msh",
         "caseE2_snag40_medium", "Case E2: 40 N back snag", 30.0, 0, 10,
         "caseE2_snag40_medium.json"),
    ]
    for gsx, mesh_rel, prefix, title, scale, azim, elev, jname in overlay_specs:
        ax = fig.add_subplot(gsx)
        coords, tets, disp, vm = read_results_bin(mesh_rel, prefix)
        comps = [k for k in tets if "_pins" not in k and not k.endswith("_pad")]
        tris_all = component_surface(coords, tets, comps, subdivide=False)
        mag_mm = np.linalg.norm(disp, axis=1) * 1000.0
        pts_def = coords + scale * disp * 1000.0
        smd = render_surface(ax, pts_def, tris_all, mag_mm, "viridis",
                             azim=azim, elev=elev, shade=False, alpha=0.90)
        render_wireframe(ax, coords, tris_all, azim, elev, color="#2A2A2A",
                         alpha=0.32, lw=0.10)
        meta = load_json(jname)
        ax.set_title(f"{title} ({scale:.0f}x)\n"
                     f"max disp {meta['max_displacement_mm']:.3f} mm",
                     fontsize=9.0)
        ax.text(0.5, -0.01, "wireframe = undeformed, colour = deflected",
                transform=ax.transAxes, ha="center", va="top", fontsize=6.6, color=SLATE)
        add_cbar(fig, smd, ax, "Displacement (mm)", orientation="horizontal",
                 fraction=0.05, pad=0.18, nticks=4)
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


# ------------------------- Figure 07 -------------------------
def plot_realworld_carrying_and_twist():
    specs = [
        ("Case E1: 50 N Open-Palm Carry\n(Pose 1, -Y dorsal)",
         "analysis/meshes/hand_pose1_open_medium.msh", "caseE1_tray50_medium", 35.0, -55, 16),
        ("Case F: 150 N Hook-Grip Bag Carry\n(Pose 3, +Z pull-out)",
         "analysis/meshes/hand_pose3_grasp_medium.msh", "caseF_bag150_medium", 45.0, -55, 18),
        ("Case G: 3.5 N*m Jar Lid Twist\n(Pose 3, grasp-axis torsion)",
         "analysis/meshes/hand_pose3_grasp_medium.msh", "caseG_twist35_medium", 25.0, -55, 18),
    ]
    fig = plt.figure(figsize=(16.8, 5.6))
    gs = fig.add_gridspec(1, 3, wspace=0.12)
    for col, (title, mesh_rel, prefix, scale, azim, elev) in enumerate(specs):
        ax = fig.add_subplot(gs[0, col])
        coords, tets, disp, vm = read_results_bin(mesh_rel, prefix)
        meta = load_json(f"{prefix}.json")
        comps = [k for k in tets if "_pins" not in k and not k.endswith("_pad")]
        tris_all = component_surface(coords, tets, comps, subdivide=False)
        pts_def = coords + scale * disp * 1000.0
        vmax = min(float(np.percentile(vm, 99.6)) * 1.15, meta["global_peak_nodal_vm_MPa"])
        sm = render_surface(ax, pts_def, tris_all, vm, "turbo", vmin=0.0, vmax=max(vmax, 10.0),
                            azim=azim, elev=elev, shade=True, alpha=0.94)
        render_wireframe(ax, coords, tris_all, azim, elev, color="#222222", alpha=0.25, lw=0.08)
        db_vm = meta["palm_regions"]["dorsal_bridge_peak_vm_MPa"]
        ax.set_title(f"{title}\nmax disp {meta['max_displacement_mm']:.3f} mm ({scale:.0f}x)", fontsize=9.2)
        ax.text(0.5, -0.01,
                f"dorsal bridge peak VM {db_vm:.1f} MPa | "
                f"Al FoS {meta['min_yield_fos_aluminum']:.2f} ({meta['min_yield_fos_aluminum_component']})",
                transform=ax.transAxes, ha="center", va="top", fontsize=6.7, color=SLATE)
        add_cbar(fig, sm, ax, "Nodal von Mises (MPa)", orientation="horizontal",
                 fraction=0.05, pad=0.18, nticks=4)
    fig.suptitle("Real-world carrying and torsion: exterior von Mises stress and deformed wireframe overlays",
                 fontsize=11.8, y=0.97)
    fig.text(0.5, 0.012,
             "Colorbars show visible exterior surface nodal VM; buried pin and inner-yoke element peaks are tabulated in Table 3.1.",
             ha="center", va="bottom", fontsize=8.0, style="italic", color=SLATE)
    fig.subplots_adjust(left=0.02, right=0.98, bottom=0.17, top=0.80)
    out = FIG / "07_realworld_carrying_and_twist.png"
    fig.savefig(out)
    plt.close(fig)
    print("saved", out)


# ------------------------- Figure 08 -------------------------
def plot_realworld_capability_envelope():
    ana = load_json("analytical_checks.json")
    # Compute exact max safe payload at FoS = 2.0 (min of Al and steel yield FoS scaling)
    rows = [
        ("A: Pinch", "caseA_pinch40_medium.json", 40.0 / 9.81, "222 N (T)", BLUE),
        ("B: Grasp", "caseB_grasp_medium.json", 100.0 / 9.81, "180 N (T/finger)", BLUE),
        ("C: Lateral", "caseC_lateral50_medium.json", 50.0 / 9.81, "n/a (lateral)", SLATE),
        ("E1: Tray", "caseE1_tray50_medium.json", 50.0 / 9.81, "145 N (T/finger)", EMERALD),
        ("E2: Snag", "caseE2_snag40_medium.json", 40.0 / 9.81, "485 N (T)", VERMILION),
        ("F: Bag Hook", "caseF_bag150_medium.json", 150.0 / 9.81, "149 N (T/finger)", EMERALD),
        ("H1: Poke", "caseH1_poke40_medium.json", 40.0 / 9.81, "63 N (C)", AMBER),
        ("H2: Key", "caseH2_key30_medium.json", 30.0 / 9.81, "n/a (lateral)", SLATE),
    ]
    labels, safe_kg, act_n, act_lbls, cols = [], [], [], [], []
    for lab, fn, ref_kg, albl, col in rows:
        d = load_json(fn)
        min_fos = min(d["min_yield_fos_aluminum"], d["min_yield_fos_steel"])
        safe = ref_kg * (min_fos / 2.0)
        labels.append(lab)
        safe_kg.append(safe)
        cols.append(col)
        act_lbls.append(albl)
    # Per-finger ideal-pin FBD / actuator holding force (N)
    act_forces = [
        ana["index_4bar_fbd_40N"]["analytical"]["actuator_pushrod_N"],
        180.0,  # nominal per-finger grasp tension estimate
        0.0,
        145.0,  # per-finger tray carry demand (~580 N / 4 fingers)
        ana["index_4bar_fbd_E2_40N"]["analytical"]["actuator_pushrod_N"],
        ana["index_4bar_fbd_F_150N"]["analytical"]["actuator_pushrod_N"],
        ana["index_4bar_fbd_H1_40N"]["analytical"]["actuator_pushrod_N"],
        0.0,
    ]
    x = np.arange(len(labels))
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.8, 5.0))
    bars1 = ax1.bar(x, safe_kg, color=cols, edgecolor="#1A1A18", lw=0.5, width=0.62)
    for b, v in zip(bars1, safe_kg):
        ax1.text(b.get_x() + b.get_width() / 2, v + 0.8, f"{v:.1f} kg", ha="center", va="bottom", fontsize=7.5)
    ax1.set_xticks(x)
    ax1.set_xticklabels(labels, rotation=20, ha="right")
    ax1.set_ylabel("Max structural payload at FoS = 2.0 (kg)")
    ax1.set_title("(a) Structural yield payload envelope (FoS >= 2.0)\n(Case G Jar Twist: 4.14 N*m safe torque at FoS = 2.0)")
    ax1.set_ylim(0, max(safe_kg) * 1.18)
    ax1.grid(True, axis="y")

    bars2 = ax2.bar(x, act_forces, color=cols, edgecolor="#1A1A18", lw=0.5, width=0.62)
    for b, v, al in zip(bars2, act_forces, act_lbls):
        txt = f"{v:.0f} N\n{al.split('(')[-1].rstrip(')')}" if v > 0 else "Out-of-plane"
        ax2.text(b.get_x() + b.get_width() / 2, v + 10, txt, ha="center", va="bottom", fontsize=6.8)
    ax2.set_xticks(x)
    ax2.set_xticklabels(labels, rotation=20, ha="right")
    ax2.set_ylabel("Per-finger ideal-pin COTS actuator force (N)")
    ax2.set_title("(b) Required COTS linear actuator force (T = tension, C = compression)")
    ax2.set_ylim(0, max(act_forces) * 1.22)
    ax2.grid(True, axis="y")

    fig.suptitle("Rev C real-world fitness-for-use capability envelope and actuator demand", fontsize=11.8, y=0.98)
    fig.subplots_adjust(left=0.06, right=0.99, bottom=0.18, top=0.86, wspace=0.20)
    out = FIG / "08_realworld_capability_envelope.png"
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
    plot_realworld_carrying_and_twist()
    plot_realworld_capability_envelope()


if __name__ == "__main__":
    main()
