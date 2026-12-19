#!/usr/bin/env python3
"""Utilities to parse the study MSH files and extract Tet10 exterior surface faces.

Used by plotting and surface-load inspection scripts. All coordinates returned in mm.
"""

import numpy as np
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def parse_msh(path):
    lines = open(path).read().splitlines()
    # physical names
    i = lines.index("$PhysicalNames")
    n = int(lines[i + 1])
    names = {}
    for k in range(n):
        p = lines[i + 2 + k].split()
        names[int(p[1])] = p[2].strip('"')
    i = lines.index("$Nodes")
    hdr = lines[i + 1].split()
    nb, nn = int(hdr[0]), int(hdr[1])
    i += 3
    tags = np.array([int(lines[i + k]) for k in range(nn)], dtype=np.int64)
    i += nn
    coords = np.empty((nn, 3), dtype=np.float64)
    for k in range(nn):
        coords[k] = [float(x) for x in lines[i + k].split()]
    coords *= 1000.0  # m -> mm
    tag_to_idx = {int(t): j for j, t in enumerate(tags)}
    i = lines.index("$Elements")
    hdr = lines[i + 1].split()
    nb, ne = int(hdr[0]), int(hdr[1])
    i += 2
    comp_tets = {}
    comp_elem_tags = {}
    for b in range(nb):
        p = lines[i].split()
        dim, etag, etype, cnt = int(p[0]), int(p[1]), int(p[2]), int(p[3])
        i += 1
        conn = np.empty((cnt, 10), dtype=np.int64)
        etags = np.empty(cnt, dtype=np.int64)
        for k in range(cnt):
            row = lines[i + k].split()
            etags[k] = int(row[0])
            conn[k] = [int(x) for x in row[1:11]]
        i += cnt
        idx = np.vectorize(tag_to_idx.get)(conn)
        # Convert Gmsh T10 node ordering (8=(2,3), 9=(1,3)) to VTK/Abaqus
        # ordering (8=(1,3), 9=(2,3)) used by CrucibleFEA and TET_FACES below.
        idx[:, [8, 9]] = idx[:, [9, 8]]
        cname = names[etag]
        comp_tets[cname] = idx
        comp_elem_tags[cname] = etags
    return coords, comp_tets


# T10 face extraction from VTK/Abaqus ordering (matching CrucibleFEA load_msh)
TET_FACES = [
    (0, 1, 2),
    (0, 1, 3),
    (0, 2, 3),
    (1, 2, 3),
]
EDGE_MID = {
    (0, 1): 4,
    (1, 2): 5,
    (0, 2): 6,
    (0, 3): 7,
    (1, 3): 8,
    (2, 3): 9,
}


def mid_idx(a, b):
    if a > b:
        a, b = b, a
    return EDGE_MID[(a, b)]


def extract_surface_faces(coords, tets):
    """Return linear sub-triangles and T6 face connectivity for exterior faces.

    Outputs:
      tris: (M,3) indices for the 4 linear sub-triangles per T6 face (not subdivided)
      t6: (K,6) node indices per exterior T6 face, oriented outward
      tri_t6: (M,) mapping sub-triangle to T6 face id
    """
    n_elem = len(tets)
    # count sorted corner keys
    keys = {}
    for e in range(n_elem):
        el = tets[e]
        for a, b, c in TET_FACES:
            key = tuple(sorted((int(el[a]), int(el[b]), int(el[c]))))
            rec = keys.get(key)
            if rec is None:
                keys[key] = [1, e, a, b, c]
            else:
                rec[0] += 1
    t6_faces = []
    all_tris = []
    tri_map = []
    for key, rec in keys.items():
        if rec[0] != 1:
            continue
        cnt, e, a, b, c_at = rec
        el = tets[e]
        # original face nodes [c0,c1,c2,m01,m12,m20]
        f = [
            int(el[a]),
            int(el[b]),
            int(el[c_at]),
            int(el[mid_idx(a, b)]),
            int(el[mid_idx(b, c_at)]),
            int(el[mid_idx(a, c_at)]),
        ]
        # orient outward
        p0, p1, p2 = coords[f[0]], coords[f[1]], coords[f[2]]
        n = np.cross(p1 - p0, p2 - p0)
        tet_c = coords[el[:4]].mean(axis=0)
        cen = (p0 + p1 + p2) / 3.0
        if np.dot(n, cen - tet_c) < 0:
            f = [f[0], f[2], f[1], f[5], f[4], f[3]]
        t6_faces.append(f)
        # split T6 into 4 sub-triangles (linearized using all 6 nodes)
        c0, c1, c2, m01, m12, m20 = f
        fid = len(t6_faces) - 1
        for tri in (
            (c0, m01, m20),
            (m01, c1, m12),
            (m20, m12, c2),
            (m01, m12, m20),
        ):
            all_tris.append(tri)
            tri_map.append(fid)
    return (
        np.asarray(all_tris, dtype=np.int64),
        np.asarray(t6_faces, dtype=np.int64),
        np.asarray(tri_map, dtype=np.int64),
    )


def face_geom(coords, t6_faces):
    """Simple centroid and area for T6 faces (linear corner triangles)."""
    p0 = coords[t6_faces[:, 0]]
    p1 = coords[t6_faces[:, 1]]
    p2 = coords[t6_faces[:, 2]]
    cen = (p0 + p1 + p2) / 3.0
    n = np.cross(p1 - p0, p2 - p0)
    area = 0.5 * np.linalg.norm(n, axis=1)
    n /= np.maximum(np.linalg.norm(n, axis=1)[:, None], 1e-12)
    return cen, n, area
