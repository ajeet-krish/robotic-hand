#!/usr/bin/env python3
"""Automated QA gate for the Rev D five-sheet engineering drawing package.

Uses pdfplumber on drawings/dexterous_hand_revD_drawings.pdf and the native
drawings/dexterous_hand_revD.scdwg to verify:
  - 5 A3 landscape vector PDF pages, sheet numbers HAND-REV-D-01..05
  - 0 word-to-word visual overlaps on Sheets 2..5 and across all 5 sheets
  - 0 line segments crossing text word interiors; explicit checks for Sheet 1
    balloons 22/24, Sheet 2 BORE, Sheet 3 Detail A/B callouts, Sheet 4 THUMB,
    and Sheet 5 SECTION
  - Sheet 1/2/3/4/5 stealth_red material labels, Item 9 BOM normalization,
    (MEASURED 4.000), and no legacy white-finish label or truncated gap value
  - 0 note/table text below y = 635 pt in the Title Block zone x > 600 pt
  - Sheet 1 BOM TOTAL row internal vertical padding >= 2 pt
  - Detail Notes leading 8.5..9.0 pt on Sheets 3..5; Sheet 4 notes clear of
    Title Block border y = 640.6 pt by >= 10 pt
  - 0 text crossing the Title Block top border (y = 640.6 pt, x >= 652 pt)
  - 0 text outside the drawing border
  - exact BOM total sum, mass decomposition 487.45 = 268.46 + 43.21 + 133.43
    + 42.35 g, and title block mass parity to 0.01 g against the locked audit
  - required per-sheet annotations and 300 DPI PNG exports
  - locked Rev D CAD/exports and archived Rev B/C files unchanged.
"""

from __future__ import annotations
import hashlib, json, math, re, sys, zipfile
from collections import defaultdict
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path
import pdfplumber
from PIL import Image

ROOT = Path(__file__).resolve().parent.parent
DRAW = ROOT / "drawings"
PDF = DRAW / "dexterous_hand_revD_drawings.pdf"
SCDWG = DRAW / "dexterous_hand_revD.scdwg"
AUDIT = ROOT / "audit" / "revD_kinematics_verification.json"
MASS_AUDIT = ROOT / "audit" / "revD_mass_reconciliation.json"
OUT = ROOT / "audit" / "revD_drawings_qa.json"
MM = 72.0 / 25.4
PAGE_W = 420.0
PAGE_H = 297.0
INNER = (10.0, 10.0, 410.0, 287.0)
TITLE_BLOCK_BORDER_PT = 640.6
DESCENDERS = set("gjpqy,;()[]{}|@$")
FORBIDDEN = {
    "legacy_white_finish": "Ceramic" + " White",
    "truncated_measured_gap": "3.999" + "985",
}
MAT_DARK = "Al 7075-T6 (Type III Dark Gunmetal)"
MAT_SATIN = "Al 7075-T6 (Satin Titanium / Clear Anodize)"
MAT_OBSID = "Al 7075-T6 (Type III Matte Obsidian)"
MAT_CRIM = "Al 7075-T6 (Type II Aerospace Crimson Red)"
MAT_STEEL = "17-4PH H900 Steel (Polished)"
MAT_PAD = "Silicone Elastomer (Charcoal)"


def r2(x):
    return Decimal(str(x)).quantize(Decimal("0.01"), rounding=ROUND_HALF_UP)


def sha256(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def visual_box(c, page):
    size_pt = c["size"]
    f = c["matrix"][5]
    baseline_top = page.height - f
    cap = 0.70 * size_pt
    desc = 0.20 * size_pt
    return (c["x0"], baseline_top - cap, c["x1"], baseline_top + desc)


def word_box(w):
    size = w.get("size") or (w["bottom"] - w["top"])
    cap = 0.70 * size
    desc = 0.20 * size if any(ch in DESCENDERS for ch in w["text"]) else 0.0
    return (w["x0"], w["top"] - cap, w["x1"], w["top"] + desc)


def seg_rect_hit(x0, y0, x1, y1, rx0, ry0, rx1, ry1):
    dx = x1 - x0
    dy = y1 - y0
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, x0 - rx0), (dx, rx1 - x0), (-dy, y0 - ry0), (dy, ry1 - y0)):
        if abs(p) < 1e-12:
            if q < 0:
                return False
        else:
            r = q / p
            if p < 0:
                if r > t1:
                    return False
                if r > t0:
                    t0 = r
            else:
                if r < t0:
                    return False
                if r < t1:
                    t1 = r
    return t0 < t1


def page_segments(page):
    segs = []
    for ln in page.lines:
        pts = ln.get("pts") or []
        if len(pts) < 2:
            continue
        for k in range(len(pts) - 1):
            x0, y0 = pts[k]
            x1, y1 = pts[k + 1]
            if abs(x1 - x0) < 1e-6 and abs(y1 - y0) < 1e-6:
                continue
            segs.append((x0, y0, x1, y1))
    return segs


def seg_crosses_word(seg, box, margin=0.10 * MM):
    x0, y0, x1, y1 = seg
    a0, b0, a1, b1 = box[0] + margin, box[1] + margin, box[2] - margin, box[3] - margin
    if a1 <= a0 or b1 <= b0:
        return False
    return seg_rect_hit(x0, y0, x1, y1, a0, b0, a1, b1)


def crossing_words(words, segs, diagonal_only=False):
    hits = []
    for text, box in words:
        for x0, y0, x1, y1 in segs:
            if diagonal_only and (abs(x1 - x0) <= 0.5 or abs(y1 - y0) <= 0.5):
                continue
            if seg_crosses_word((x0, y0, x1, y1), box):
                hits.append(
                    {"word": text, "x_mm": round(x0 / MM, 1), "y_mm": round(y0 / MM, 1)}
                )
                break
    return hits


def is_zone_label(c):
    x0, x1 = c["x0"] / MM, c["x1"] / MM
    y0, y1 = c["top"] / MM, c["bottom"] / MM
    if c["text"] not in "12345678ABCDEF":
        return False
    cx = (x0 + x1) / 2
    cy = (y0 + y1) / 2
    top_bottom_x = any(abs(cx - (35.0 + 50.0 * k)) < 3.0 for k in range(8))
    in_top_band = top_bottom_x and (cy < 17.0 or cy > 280.0)
    in_side_band = c["text"] in "ABCDEF" and (cx < 12.0 or cx > 408.0)
    return in_top_band or in_side_band


def extract_title_block_mass(page):
    words = page.extract_words()
    labels = [
        w for w in words if w["text"].strip().lower() == "mass" and w["top"] / MM > 235
    ]
    if not labels:
        return None
    lab = max(labels, key=lambda w: w["x0"])
    best = None
    bd = 1e9
    for w in words:
        if re.match(r"^\d+\.\d+$", w["text"]):
            dx = (w["x0"] - lab["x0"]) / MM
            dy = (w["top"] - lab["top"]) / MM
            if -20 < dx < 40 and -30 < dy < 30:
                d = (dx * dx + dy * dy) ** 0.5
                if d < bd:
                    bd = d
                    best = Decimal(w["text"])
    return best


def normtok(s):
    return re.sub(r"[^A-Z0-9Ø]", "", s.upper())


def scdwg_text_pieces(drawing, prefixes=(), names=()):
    out = []
    for s in drawing["symbols"]:
        if any(s["name"].startswith(p) for p in prefixes) or s["name"] in names:
            for pc in s["pieces"]:
                if "text" in pc:
                    t = pc["text"]
                    txt = "".join(x.get("text", "") for x in t["content"])
                    out.append((s["name"], txt, t["at"], t["cap_mm"]))
    return out


def balloon_circumference_check(drawing):
    sym = next((s for s in drawing["symbols"] if s["name"] == "BALLOONS_S1"), None)
    res = {}
    if sym is None:
        return {"found_symbol": False, "balloons": res}
    arcs = []
    lines = []
    texts = []
    for pc in sym["pieces"]:
        if "text" in pc:
            txt = "".join(x.get("text", "") for x in pc["text"]["content"])
            texts.append((txt, pc["text"]["at"]))
        elif "stroke" in pc:
            for seg in pc["stroke"]["path"]:
                if seg.get("type") == "line":
                    lines.append((seg["a"], seg["b"]))
                elif seg.get("type") == "arc" and "center" in seg:
                    c = seg["center"]
                    r = seg["radius"]
                    if not arcs or all(
                        math.hypot(c[0] - a[0], c[1] - a[1]) > 0.01
                        or abs(r - rr) > 0.01
                        for a, rr in arcs
                    ):
                        arcs.append((c, r))
    for num in ("22", "24"):
        cand = [at for txt, at in texts if txt == num and at[0] > 85]
        if not cand:
            res[num] = {"found": False, "ok": False}
            continue
        at = cand[0]
        if not arcs:
            res[num] = {"found": True, "arc_found": False, "ok": False}
            continue
        center, r = min(
            arcs, key=lambda cr: math.hypot(cr[0][0] - at[0], cr[0][1] - at[1])
        )
        # nearest endpoint and minimum segment distance to center
        endpoint_d = min(
            (
                math.hypot(pt[0] - center[0], pt[1] - center[1])
                for a, b in lines
                for pt in (a, b)
            ),
            default=999,
        )
        min_seg_d = 999.0
        for a, b in lines:
            dx = b[0] - a[0]
            dy = b[1] - a[1]
            L2 = dx * dx + dy * dy
            if L2 < 1e-12:
                continue
            t = max(
                0.0, min(1.0, ((center[0] - a[0]) * dx + (center[1] - a[1]) * dy) / L2)
            )
            qx, qy = a[0] + t * dx, a[1] + t * dy
            min_seg_d = min(min_seg_d, math.hypot(center[0] - qx, center[1] - qy))
        res[num] = {
            "found": True,
            "center": center,
            "radius": round(r, 4),
            "endpoint_distance_mm": round(endpoint_d, 4),
            "endpoint_delta_mm": round(abs(endpoint_d - r), 4),
            "min_leader_distance_mm": round(min_seg_d, 4),
            "on_circumference": abs(endpoint_d - r) < 0.05,
            "outside_interior": min_seg_d >= r - 0.05,
            "ok": abs(endpoint_d - r) < 0.05 and min_seg_d >= r - 0.05,
        }
    return {"found_symbol": True, "balloons": res}


def main():
    checks = {}
    problems = []
    audit = json.loads(AUDIT.read_text())
    drawing = json.loads(zipfile.ZipFile(SCDWG).read("drawing.json"))
    pdf = pdfplumber.open(PDF)
    checks["page_count"] = len(pdf.pages)
    checks["page_sizes_mm"] = [
        [round(p.width / MM, 2), round(p.height / MM, 2)] for p in pdf.pages
    ]
    if len(pdf.pages) != 5:
        problems.append(f"expected 5 pages, got {len(pdf.pages)}")
    for i, p in enumerate(pdf.pages, 1):
        if abs(p.width / MM - 420) > 0.5 or abs(p.height / MM - 297) > 0.5:
            problems.append(f"page {i} not A3 landscape")

    # word boxes, word overlaps, line crossings, border overflow, title block crossings
    page_words = []
    page_segs = []
    word_overlaps = []
    tb_cross = []
    outside = []
    for pi, page in enumerate(pdf.pages, 1):
        ws = page.extract_words(extra_attrs=["size"])
        wb = [(w["text"], word_box(w)) for w in ws]
        page_words.append(wb)
        segs = page_segments(page)
        page_segs.append(segs)
        per_ov = []
        for i in range(len(wb)):
            a, ba = wb[i]
            for j in range(i + 1, len(wb)):
                b, bb = wb[j]
                ox = min(ba[2], bb[2]) - max(ba[0], bb[0])
                oy = min(ba[3], bb[3]) - max(ba[1], bb[1])
                if ox > 0.05 and oy > 0.05:
                    per_ov.append(
                        {
                            "a": a,
                            "b": b,
                            "x_mm": round(ba[0] / MM, 1),
                            "top_mm": round(ba[1] / MM, 1),
                            "overlap_pt": [round(ox, 2), round(oy, 2)],
                        }
                    )
        word_overlaps.append({"page": pi, "count": len(per_ov), "examples": per_ov[:8]})
        chars = [c for c in page.chars if c["text"].strip()]
        for c in chars:
            x0, y0, x1, y1 = visual_box(c, page)
            if c["text"] in "12345678ABCDEF" or (
                c["text"] in "A3" and c["x0"] / MM < 20 and y1 / MM > 288
            ):
                continue
            if is_zone_label(c):
                continue
            if (
                x0 / MM < INNER[0] - 0.35
                or x1 / MM > INNER[2] + 0.35
                or y0 / MM < INNER[1] - 0.35
                or y1 / MM > INNER[3] + 0.35
            ):
                outside.append(
                    {
                        "page": pi,
                        "char": c["text"],
                        "x_mm": round(x0 / MM, 1),
                        "y_mm": round(y0 / MM, 1),
                    }
                )
        for w in ws:
            if (
                w["x0"] >= 652.0
                and w["x0"] <= 410.0 * MM
                and w["top"] < TITLE_BLOCK_BORDER_PT < w["bottom"]
            ):
                tb_cross.append(
                    {
                        "page": pi,
                        "word": w["text"],
                        "top": round(w["top"], 1),
                        "bottom": round(w["bottom"], 1),
                    }
                )

    checks["word_overlaps"] = word_overlaps
    checks["word_overlap_total"] = sum(o["count"] for o in word_overlaps)
    checks["word_overlaps_sheets_2_5"] = [
        word_overlaps[i]["count"] for i in (1, 2, 3, 4)
    ]
    checks["title_block_crossings"] = tb_cross
    checks["outside_border"] = outside
    if checks["word_overlap_total"]:
        problems.append(f"word overlaps: {checks['word_overlap_total']}")
    if any(checks["word_overlaps_sheets_2_5"]):
        problems.append(
            f"word overlaps on sheets 2..5: {checks['word_overlaps_sheets_2_5']}"
        )
    if tb_cross:
        problems.append(f"title block crossings: {len(tb_cross)}")
    if outside:
        problems.append(f"text outside border: {len(outside)}")

    # line vs word crossings (global and explicit named checks)
    line_cross = []
    diag_cross = []
    all_cross_total = 0
    all_diag_total = 0
    for pi, page in enumerate(pdf.pages, 1):
        hits = crossing_words(
            page_words[pi - 1], page_segs[pi - 1], diagonal_only=False
        )
        dhits = crossing_words(
            page_words[pi - 1], page_segs[pi - 1], diagonal_only=True
        )
        all_cross_total += len(hits)
        all_diag_total += len(dhits)
        line_cross.append({"page": pi, "count": len(hits), "examples": hits[:8]})
        diag_cross.append({"page": pi, "count": len(dhits), "examples": dhits[:8]})
    checks["line_word_crossings"] = line_cross
    checks["line_word_crossing_total"] = all_cross_total
    checks["diagonal_leader_crossings"] = diag_cross
    checks["diagonal_leader_crossing_total"] = all_diag_total
    if all_cross_total:
        problems.append(f"line segments crossing text words: {all_cross_total}")
    if all_diag_total:
        problems.append(f"diagonal leaders crossing text words: {all_diag_total}")

    explicit = {}
    # Sheet 1 balloons 22 and 24: word crossings and circumference landing
    p1_balloon_words = [
        (t, b)
        for t, b in page_words[0]
        if t in ("22", "24") and 88.0 <= b[0] / MM <= 97.0
    ]
    explicit["sheet1_balloons_22_24"] = {
        "words_found": [t for t, _ in p1_balloon_words],
        "crossing_count": len(crossing_words(p1_balloon_words, page_segs[0])),
        "circumference": balloon_circumference_check(drawing),
    }
    if set(t for t, _ in p1_balloon_words) != {"22", "24"}:
        problems.append("Sheet 1 balloons 22/24 words not found for explicit check")
    if explicit["sheet1_balloons_22_24"]["crossing_count"]:
        problems.append("Sheet 1 balloons 22/24 leader crosses numeral")
    circ = explicit["sheet1_balloons_22_24"]["circumference"]
    if not all(circ["balloons"].get(n, {}).get("ok") for n in ("22", "24")):
        problems.append("Sheet 1 balloons 22/24 leader not on circumference")

    # Sheet 2 BORE
    p2_bore = [(t, b) for t, b in page_words[1] if t == "BORE"]
    explicit["sheet2_bore"] = {
        "words_found": len(p2_bore),
        "crossing_count": len(crossing_words(p2_bore, page_segs[1])),
    }
    if not p2_bore:
        problems.append("Sheet 2 BORE target words not found")
    if explicit["sheet2_bore"]["crossing_count"]:
        problems.append("Sheet 2 BORE crossed by leader")

    # Sheet 3 Detail A/B titles and callout text
    pip_lines = []
    for s in drawing["symbols"]:
        if s["name"] in ("CALLOUT_PIP_A_S3", "CALLOUT_PIP_B_S3"):
            for pc in s["pieces"]:
                if "text" in pc:
                    pip_lines.append(
                        "".join(x.get("text", "") for x in pc["text"]["content"])
                    )
    pip_tokens = {normtok(t) for line in pip_lines for t in line.split() if normtok(t)}
    p3_targets = [
        (t, b)
        for t, b in page_words[2]
        if normtok(t) in pip_tokens and normtok(t) not in ("A", "B", "-")
    ]
    explicit["sheet3_detail_ab_callouts"] = {
        "block_lines": len(pip_lines),
        "target_words_found": len(p3_targets),
        "crossing_count": len(crossing_words(p3_targets, page_segs[2])),
    }
    if not p3_targets:
        problems.append("Sheet 3 Detail A/B target words not found")
    if explicit["sheet3_detail_ab_callouts"]["crossing_count"]:
        problems.append("Sheet 3 Detail A/B title/callout text crossed by leader")

    # Sheet 4 header word THUMB
    p4_thumb = [
        (t, b)
        for t, b in page_words[3]
        if t == "THUMB" and 260.0 <= b[0] / MM <= 270.0 and 70.0 <= b[1] / MM <= 76.0
    ]
    explicit["sheet4_thumb_header"] = {
        "words_found": len(p4_thumb),
        "crossing_count": len(crossing_words(p4_thumb, page_segs[3])),
    }
    if not p4_thumb:
        problems.append("Sheet 4 THUMB header word not found")
    if explicit["sheet4_thumb_header"]["crossing_count"]:
        problems.append("Sheet 4 THUMB header crossed by leader")

    # Sheet 5 header word SECTION
    p5_sec = [
        (t, b)
        for t, b in page_words[4]
        if t == "SECTION" and 140.0 <= b[0] / MM <= 155.0 and 65.0 <= b[1] / MM <= 75.0
    ]
    explicit["sheet5_section_header"] = {
        "words_found": len(p5_sec),
        "crossing_count": len(crossing_words(p5_sec, page_segs[4])),
    }
    if not p5_sec:
        problems.append("Sheet 5 SECTION header word not found")
    if explicit["sheet5_section_header"]["crossing_count"]:
        problems.append("Sheet 5 SECTION header crossed by leader")
    checks["explicit_leader_checks"] = explicit

    # forbidden text in outputs
    pdf_text = "\n".join((p.extract_text() or "") for p in pdf.pages)
    scdwg_raw = zipfile.ZipFile(SCDWG).read("drawing.json").decode("utf-8")
    builder_text = (ROOT / "scripts" / "revD_drawings_build.py").read_text()
    checks["forbidden_occurrences"] = {
        "pdf": {k: pdf_text.count(v) for k, v in FORBIDDEN.items()},
        "scdwg": {k: scdwg_raw.count(v) for k, v in FORBIDDEN.items()},
        "builder": {k: builder_text.count(v) for k, v in FORBIDDEN.items()},
    }
    for src in ("pdf", "scdwg", "builder"):
        for k, v in checks["forbidden_occurrences"][src].items():
            if v:
                problems.append(f"forbidden content {k!r} found {v} times in {src}")

    # Sheet numbers and titles
    ids = [
        "HAND-REV-D-01",
        "HAND-REV-D-02",
        "HAND-REV-D-03",
        "HAND-REV-D-04",
        "HAND-REV-D-05",
    ]
    sheet_ids_found = []
    for i, page in enumerate(pdf.pages):
        txt = page.extract_text() or ""
        sheet_ids_found.append(ids[i] in txt and f"Sheet {i + 1} of 5" in txt)
    checks["sheet_numbers_ok"] = sheet_ids_found
    if not all(sheet_ids_found):
        problems.append("sheet identification numbers/sheet counts missing")
    titles = [s["title_block_overrides"].get("title", "") for s in drawing["sheets"]]
    checks["sheet_titles"] = titles
    # blank-after-colon notes hygiene
    blank_colon = []
    for s in drawing["symbols"]:
        for pc in s["pieces"]:
            if "text" in pc and pc["text"].get("content"):
                txt = "".join(x.get("text", "") for x in pc["text"]["content"])
                for line in txt.split("\n"):
                    st = line.strip()
                    if re.search(
                        r"(?i)(position|coaxiality|flatness|perpendicularity|datums?)\s*:\s*$",
                        st,
                    ):
                        blank_colon.append((s["name"], st[:80]))
    checks["blank_after_colon_notes"] = blank_colon

    # BOM rows parsed from SCDWG (item data + total row)
    bom_y = defaultdict(list)
    bom_line_pts = []
    bom_total_piece = None
    for s in drawing["symbols"]:
        if not s["name"].startswith("BOM_S1"):
            continue
        for pc in s["pieces"]:
            if "text" in pc:
                t = pc["text"]
                txt = "".join(x.get("text", "") for x in t["content"])
                bom_y[round(t["at"][1], 2)].append((t["at"][0], txt, t["cap_mm"]))
                if txt.startswith("TOTAL ASSEMBLY MASS"):
                    bom_total_piece = (txt, t["at"], t["cap_mm"])
            elif "stroke" in pc:
                for seg in pc["stroke"]["path"]:
                    if seg.get("type") == "line":
                        bom_line_pts.append((seg["a"], seg["b"]))
    bom_rows = {}
    for y, cells in bom_y.items():
        if len(cells) == 7:
            ordered = [txt for x, txt, cap in sorted(cells)]
            if ordered[0].strip().isdigit():
                bom_rows[int(ordered[0])] = {"y": y, "cells": ordered}
    checks["bom_rows_parsed"] = len(bom_rows)
    if len(bom_rows) != 25:
        problems.append(f"expected 25 parsed BOM rows, got {len(bom_rows)}")

    expected_mat = {}
    expected_mat[1] = MAT_DARK
    for i in (2, 17):
        expected_mat[i] = MAT_OBSID
    for i in (3, 5, 8, 20):
        expected_mat[i] = MAT_CRIM
    for i in (4, 6, 7, 9, 15, 25):
        expected_mat[i] = MAT_STEEL
    for i in (16, 24):
        expected_mat[i] = MAT_PAD
    for i in (10, 11, 12, 13, 14, 18, 19, 21, 22, 23):
        expected_mat[i] = MAT_SATIN
    mat_errors = []
    for item, exp in sorted(expected_mat.items()):
        if item not in bom_rows:
            mat_errors.append(f"item {item} missing from BOM")
            continue
        got = bom_rows[item]["cells"][3]
        if got != exp:
            mat_errors.append(f"item {item} material {got!r} != {exp!r}")
    checks["bom_material_errors"] = mat_errors
    if mat_errors:
        problems.extend(mat_errors)
    sheet2_mat = drawing["sheets"][1]["title_block_overrides"].get("material")
    checks["sheet2_title_block_material"] = sheet2_mat
    page2_text = re.sub(r"\s+", " ", pdf.pages[1].extract_text() or "")
    if sheet2_mat != MAT_DARK or MAT_DARK not in page2_text:
        problems.append("Sheet 2 Title Block material label mismatch")
    item9 = bom_rows.get(9, {}).get("cells", [])
    checks["bom_item9_row"] = item9
    if len(item9) == 7:
        if item9[2] != "4" or item9[4] != "0.53" or item9[5] != "2.10":
            problems.append(f"BOM Item 9 display not normalized: {item9[2:6]}")
    else:
        problems.append("BOM Item 9 row missing")
    page1_norm = re.sub(r"\s+", " ", pdf.pages[0].extract_text() or "")
    checks["measured_4_000_present"] = "(MEASURED 4.000)" in page1_norm
    if not checks["measured_4_000_present"]:
        problems.append("Sheet 1 (MEASURED 4.000) missing")

    # Sheet 1 BOM total row internal vertical padding (SCDWG geometry)
    horiz = sorted(
        {
            round(a[1], 3)
            for a, b in bom_line_pts
            if abs(a[1] - b[1]) < 0.01 and abs(a[0] - b[0]) > 200
        }
    )
    if bom_total_piece and len(horiz) >= 2:
        y_bot = horiz[0]
        y_row_top = horiz[1]
        txt, at, cap = bom_total_piece
        pad_bottom_mm = (at[1] - cap / 2.0) - y_bot
        pad_top_mm = y_row_top - (at[1] + cap / 2.0)
        pad_bottom_pt = pad_bottom_mm * 72.0 / 25.4
        pad_top_pt = pad_top_mm * 72.0 / 25.4
        checks["bom_total_row_padding_pt"] = {
            "top": round(pad_top_pt, 3),
            "bottom": round(pad_bottom_pt, 3),
            "total_row_height_mm": round(y_row_top - y_bot, 2),
        }
        if pad_top_pt < 2.0 or pad_bottom_pt < 2.0:
            problems.append(
                f"BOM TOTAL row padding below 2 pt: {pad_top_pt:.2f}/{pad_bottom_pt:.2f}"
            )
        if pad_top_pt > 3.1 or pad_bottom_pt > 3.1:
            problems.append(
                f"BOM TOTAL row padding above 3.1 pt: {pad_top_pt:.2f}/{pad_bottom_pt:.2f}"
            )
    else:
        problems.append("BOM TOTAL row padding could not be measured")

    # note/table lines below y=635 pt in Title Block zone x>600 pt (SCDWG)
    zone_viol = []
    zone_min_pt = None
    for sname, txt, at, cap in scdwg_text_pieces(
        drawing, prefixes=("NOTES_", "TABLE_", "BOM_", "GDT_SUMMARY_")
    ):
        x_pt = at[0] * MM
        y_visual_bottom_mm = at[1] - cap / 2.0
        topdown_pt = (PAGE_H - y_visual_bottom_mm) * MM
        if x_pt > 600.0:
            if zone_min_pt is None or topdown_pt < zone_min_pt:
                zone_min_pt = topdown_pt
            if topdown_pt > 635.0:
                zone_viol.append(
                    {
                        "symbol": sname,
                        "text": txt[:60],
                        "x_pt": round(x_pt, 1),
                        "y_topdown_pt": round(topdown_pt, 1),
                    }
                )
    checks["title_block_zone_note_table"] = {
        "violations_below_635pt": len(zone_viol),
        "examples": zone_viol[:5],
        "min_topdown_pt_in_zone": round(zone_min_pt, 1)
        if zone_min_pt is not None
        else None,
    }
    if zone_viol:
        problems.append(
            f"note/table lines below y=635 pt in title block zone: {len(zone_viol)}"
        )

    # Detail Notes leading 8.5..9.0 pt on Sheets 3..5; Sheet 4 clearance
    leading = {}
    for nm, explines in (("NOTES_S3", 13), ("NOTES_S4", 15), ("NOTES_S5", 12)):
        texts = []
        for s in drawing["symbols"]:
            if s["name"] == nm:
                for pc in s["pieces"]:
                    if "text" in pc:
                        texts.append((pc["text"]["at"][1], pc["text"]["cap_mm"]))
        ys = sorted({round(y, 4) for y, c in texts}, reverse=True)
        gaps = [(ys[i] - ys[i + 1]) * 72.0 / 25.4 for i in range(len(ys) - 1)]
        ok = len(ys) == explines and all(8.5 <= g <= 9.0 for g in gaps)
        leading[nm] = {
            "lines": len(ys),
            "expected_lines": explines,
            "leading_pt_min": round(min(gaps), 3) if gaps else None,
            "leading_pt_max": round(max(gaps), 3) if gaps else None,
            "ok": ok,
        }
        if not ok:
            problems.append(f"{nm} leading/lines out of spec: {leading[nm]}")
    checks["detail_notes_leading"] = leading
    n4 = scdwg_text_pieces(drawing, names=("NOTES_S4",))
    if n4:
        lowest_topdown = max(
            (PAGE_H - (at[1] - cap / 2.0)) * MM for _, _, at, cap in n4
        )
        clearance = TITLE_BLOCK_BORDER_PT - lowest_topdown
        checks["sheet4_notes_clearance"] = {
            "bottom_topdown_pt": round(lowest_topdown, 1),
            "title_block_border_pt": TITLE_BLOCK_BORDER_PT,
            "clearance_pt": round(clearance, 1),
            "below_630pt": lowest_topdown <= 630.0,
            "clearance_ge_10pt": clearance >= 10.0,
        }
        if lowest_topdown > 630.0:
            problems.append("Sheet 4 notes extend below y=630 pt")
        if clearance < 10.0:
            problems.append("Sheet 4 notes clearance above title block < 10 pt")
    else:
        problems.append("NOTES_S4 text missing")

    # BOM parse from PDF page 1 (cross-check) and title block masses
    page = pdf.pages[0]
    words = page.extract_words()
    item_totals = []
    total_row_val = None
    for w in words:
        x0 = w["x0"] / MM
        yb = 297.0 - w["top"] / MM
        if (
            338.0 <= x0 <= 357.5
            and 75.0 <= yb <= 160.0
            and re.match(r"^\d+\.\d+$", w["text"])
        ):
            if yb < 80.5:
                total_row_val = Decimal(w["text"])
            else:
                item_totals.append((round(yb, 1), Decimal(w["text"])))
    item_sum = r2(sum(v for _, v in item_totals))
    tb_masses = [extract_title_block_mass(p) for p in pdf.pages]
    tb_json = [
        Decimal(
            re.search(r"([0-9]+\.[0-9]+)", s["title_block_overrides"]["mass"]).group(1)
        )
        for s in drawing["sheets"]
    ]

    # BOM total row fully enclosed inside BOM frame
    bxs = []
    bys = []
    for sym in drawing["symbols"]:
        if sym["name"].startswith("BOM_S1_"):
            for pc in sym["pieces"]:
                if "stroke" in pc:
                    for seg in pc["stroke"]["path"]:
                        if seg.get("type") == "line":
                            for q in (seg["a"], seg["b"]):
                                bxs.append(q[0])
                                bys.append(q[1])
    bom_box = (min(bxs), min(bys), max(bxs), max(bys))
    p1 = pdf.pages[0]
    tot_chars = []
    for c in p1.chars:
        if not c["text"].strip():
            continue
        bx0, by0, bx1, by1 = visual_box(c, p1)
        x0m = bx0 / MM
        x1m = bx1 / MM
        y0m = 297.0 - by1 / MM
        y1m = 297.0 - by0 / MM
        if 155.0 <= x0m <= 402.0 and bom_box[1] - 0.5 <= y0m <= bom_box[1] + 5.5:
            tot_chars.append((c["text"], x0m, x1m, y0m, y1m))
    if not tot_chars:
        problems.append("BOM total row text not found near frame bottom")
    else:
        minx = min(c[1] for c in tot_chars)
        maxx = max(c[2] for c in tot_chars)
        miny = min(c[3] for c in tot_chars)
        maxy = max(c[4] for c in tot_chars)
        enclosed = (
            minx >= bom_box[0] - 0.05
            and maxx <= bom_box[2] + 0.05
            and miny >= bom_box[1] - 0.05
            and maxy <= bom_box[3]
        )
        checks["bom_box_mm"] = [round(v, 2) for v in bom_box]
        checks["bom_total_row_bbox_mm"] = [
            round(minx, 2),
            round(miny, 2),
            round(maxx, 2),
            round(maxy, 2),
        ]
        checks["bom_total_row_enclosed"] = enclosed
        if not enclosed:
            problems.append("BOM total row text is not fully enclosed inside BOM frame")

    checks["bom_item_count"] = len(item_totals)
    checks["bom_item_sum"] = str(item_sum)
    checks["bom_total_row"] = str(total_row_val)
    checks["title_block_masses_pdf"] = [
        str(x) if x is not None else None for x in tb_masses
    ]
    checks["title_block_masses_json"] = [str(x) for x in tb_json]
    created_names = [s["title_block_overrides"].get("created_by") for s in drawing["sheets"]]
    created_ok = []
    for i, page in enumerate(pdf.pages, 1):
        txt = re.sub(r"\s+", " ", page.extract_text() or "")
        created_ok.append("Ajeet Krishnasamy" in txt and "A. Jeet" not in txt)
    checks["created_by_field"] = created_names
    checks["created_by_pdf_ok"] = created_ok
    if created_names != ["Ajeet Krishnasamy"] * 5:
        problems.append(f"created_by fields not updated: {created_names}")
    if not all(created_ok):
        problems.append(f"created_by PDF text mismatch: {created_ok}")
    masses = (
        {
            b["name"]: Decimal(str(b["mass_g"]))
            for b in json.loads(
                (ROOT / "build" / "revD_drawings" / "eval_pose1.json").read_text()
            )["bodies"]
        }
        if (ROOT / "build" / "revD_drawings" / "eval_pose1.json").exists()
        else {}
    )
    if not masses:
        masses = {k: Decimal(str(v)) for k, v in audit["body_masses_g"].items()}

    def subset(names):
        return r2(sum(Decimal(str(audit["body_masses_g"][n])) for n in names))

    exp_total = r2(audit["total_mass_g"])
    exp_palm = r2(audit["pose_masses"]["pose1_open"]["palm_mass_g"])
    exp_idxpky = subset(
        [
            f"{f}_{p}"
            for f in ["index", "pinky"]
            for p in ["proximal", "middle", "distal", "pad", "link1", "link2", "pins"]
        ]
    )
    exp_thumb = subset([n for n in masses if n.startswith("thumb_")])
    exp_act = subset(
        [
            n
            for n in masses
            if n.startswith("actuator_") and not n.startswith("actuator_pins")
        ]
        + ["actuator_pins"]
    )
    checks["expected_masses"] = {
        "total": str(exp_total),
        "palm": str(exp_palm),
        "index_pinky": str(exp_idxpky),
        "thumb_stack": str(exp_thumb),
        "all_actuators": str(exp_act),
    }
    mass_problems = []
    if len(item_totals) != 25:
        mass_problems.append(f"expected 25 BOM item totals, parsed {len(item_totals)}")
    if item_sum != exp_total:
        mass_problems.append(f"BOM item sum {item_sum} != audit total {exp_total}")
    if total_row_val != exp_total:
        mass_problems.append(
            f"BOM total row {total_row_val} != audit total {exp_total}"
        )
    for i, (pdfv, jsonv) in enumerate(zip(tb_masses, tb_json), 1):
        if pdfv is None or pdfv != jsonv:
            mass_problems.append(f"sheet {i} PDF mass {pdfv} != JSON {jsonv}")
    exp_list = [exp_total, exp_palm, exp_idxpky, exp_thumb, exp_act]
    for i, (pdfv, expv) in enumerate(zip(tb_masses, exp_list), 1):
        if pdfv != expv:
            mass_problems.append(
                f"sheet {i} title block mass {pdfv} != reconciled mass {expv}"
            )
    if MASS_AUDIT.exists():
        mr = json.loads(MASS_AUDIT.read_text())
        checks["mass_reconciliation"] = mr
        if not mr.get("pass"):
            mass_problems.append("audit/revD_mass_reconciliation.json pass false")
        if r2(mr["cruciblefea_density_model_total_g"]) != exp_total:
            mass_problems.append("CrucibleFEA density model total mismatch")
    else:
        mass_problems.append("audit/revD_mass_reconciliation.json missing")
    checks["mass_problems"] = mass_problems
    if mass_problems:
        problems.extend(mass_problems)

    # Explicit mass decomposition 487.45 = 268.46 + 43.21 + 133.43 + 42.35 g
    try:
        bomsum = lambda items: r2(sum(Decimal(bom_rows[i]["cells"][5]) for i in items))
        dec_palm = Decimal(bom_rows[1]["cells"][5])
        dec_act = bomsum(range(2, 10))
        dec_fingers = bomsum(range(10, 17))
        dec_thumb = bomsum(range(17, 26))
        dec_total = (
            Decimal(total_row_val) if total_row_val is not None else Decimal("0")
        )
        dec_sum = r2(dec_palm + dec_act + dec_fingers + dec_thumb)
        dec_ok = (
            dec_total == Decimal("487.45")
            and dec_palm == Decimal("268.46")
            and dec_act == Decimal("43.21")
            and dec_fingers == Decimal("133.43")
            and dec_thumb == Decimal("42.35")
            and dec_sum == dec_total
        )
        checks["mass_decomposition"] = {
            "total": str(dec_total),
            "palm": str(dec_palm),
            "actuators": str(dec_act),
            "fingers": str(dec_fingers),
            "thumb": str(dec_thumb),
            "sum_parts": str(dec_sum),
            "difference": str(dec_total - dec_sum),
            "ok": dec_ok,
        }
        if not dec_ok:
            problems.append(
                f"mass decomposition failed: {checks['mass_decomposition']}"
            )
    except Exception as e:
        checks["mass_decomposition"] = {"ok": False, "error": str(e)}
        problems.append("mass decomposition could not be computed")

    # required annotation text
    page_text = [p.extract_text() or "" for p in pdf.pages]
    req = {
        1: [
            "HAND-REV-D-01",
            "28.00",
            "Ø63.00",
            "4.00",
            "(MEASURED 4.000)",
            "POSE 2",
            "POSE 3",
            "85°",
            "POSE 4",
            "THUMBS-UP",
            "BILL OF MATERIALS",
            "TOTAL ASSEMBLY MASS",
            "5 TO 85 DEG",
            ">= 1.50",
            ">= 2.00",
            "0 TO -165",
            "67 BODIES",
        ],
        2: [
            "HAND-REV-D-02",
            "10.00",
            "18.00",
            "Ø20.00",
            "Ø20.00 x 2.50 THK CMC BOSS PAD",
            "9.70",
            "Ø6.50",
            "Ø50.00",
            "Z=77",
            "Z=96",
            "268.46 g",
            "SECTION A-A",
            "SECTION B-B",
            "4x LOWER ACTUATOR",
            MAT_DARK,
        ],
        3: [
            "HAND-REV-D-03",
            "6.50",
            "6.00",
            "0.25",
            "14.00",
            "2.05",
            "1.70",
            "3.25",
            "6.40",
            "4.50",
            "R6.40",
            "R6.00",
            "62.39 g",
            "PER-FINGER KINEMATIC",
            "DETAIL A",
            "DETAIL B",
            "DETAIL C",
        ],
        4: [
            "HAND-REV-D-04",
            "Ø20.00 x 14.00",
            "Ø10.00",
            "Ø14.00 OD x 6.00",
            "Ø3.10 H7",
            "Ø0.02",
            "DATUM E",
            "THUMB KINEMATICS",
            "q_opp",
            "q_swing",
            "q_pron",
            "q_ip",
            "42.35 g",
            "EXPLODED VIEW",
        ],
        5: [
            "HAND-REV-D-05",
            "OD 10.00 / ID 6.80",
            "3.20",
            "1.00 MM/REV",
            "Ø4.70",
            "Ø3.40",
            "Ø5.00",
            "Ø3.10 H7",
            "Ø0.02",
            "43.21 g",
            "L_open",
            "L_closed",
            "STROKE",
            "BARREL L",
            "SLOT SPAN",
            "SCREW-BORE",
            "EXPOSED ROD",
            "EXPLODED VIEW",
            "MOTOR/ENCODER",
            "JAM NUT",
            "CLEVIS",
        ],
    }
    missing = {}
    for i, terms in req.items():
        txt = re.sub(r"\s+", " ", page_text[i - 1])
        miss = [t for t in terms if t not in txt]
        if miss:
            missing[i] = miss
    checks["missing_required_text"] = missing
    if missing:
        problems.append(f"missing required text: {missing}")

    # PNG exports at 300 DPI
    pngs = [
        "sheet1_assembly_revD.png",
        "sheet2_palm_frame_revD.png",
        "sheet3_index_finger_revD.png",
        "sheet4_thumb_cmc_revD.png",
        "sheet5_actuator_detail_revD.png",
    ]
    png_info = {}
    for name in pngs:
        p = DRAW / name
        if not p.exists():
            problems.append(f"missing PNG {name}")
            continue
        with Image.open(p) as im:
            dpi = im.info.get("dpi")
            png_info[name] = {"size": list(im.size), "mode": im.mode, "dpi": dpi}
            if im.size != (4961, 3508):
                problems.append(f"{name} size {im.size} not 4961x3508")
            if not dpi or abs(dpi[0] - 300) > 0.5 or abs(dpi[1] - 300) > 0.5:
                problems.append(f"{name} DPI {dpi} not 300")
    checks["pngs"] = png_info

    # Locked files and archived Rev B/C hashes
    locked_expected = {
        "dexterous_hand_revD.sc": "0a52f38b6c0920c0f0ffd258fb8331322aef9fc9d969e1ac555be8131122ddf8",
        "exports/revD/hand_revD_pose1_open.step": "f11a17d14d23426c5808fca7718e463f441d87d9fcbca69aa2a423b0432c6fe6",
        "exports/revD/hand_revD_pose2_pinch.step": "7fcae0df00ac1f8d11b754d16a60c1068e459e6835f3129ddd8d87edc7123dac",
        "exports/revD/hand_revD_pose3_fist.step": "6c5f481d234f1a19926d745c55648f5ae3f929fa5cfc3b00ecf5e8adc400f4e2",
        "exports/revD/hand_revD_pose4_thumbs_up.step": "47d7013ed74cb6e608537671f3920e790365c07698228b24f85e47dcb1876ddf",
        "exports/revD/palm_frame_revD.step": "941d540622696f2cbe9aafb0e9126e07e4309fd43b7b7f747be62e13fc9c83b3",
        "drawings/dexterous_hand_revB.scdwg": "a54dcc5d1d6b822e7a9f3d0b0c18e4b857f5fc88f7f1fc8ee601e2816475e497",
        "drawings/dexterous_hand_revB_drawings.pdf": "c95593cdb3c492bf1cf1a725743ef5f264b6f5974de74607e9c69553ac7bba71",
        "drawings/dexterous_hand_revB_source.sc": "8c472244d6386a07846802ab719365588ab43f12f91804c73180c4bc217a7162",
        "drawings/dexterous_hand_revC.scdwg": "681be3e104cdaac2c545f8e454d479d908f92b4df1cceae2164ea298b00085b9",
        "drawings/dexterous_hand_revC_drawings.pdf": "1c91c16a7aa9fa20a0034059593671ce50af0abd24949100f04c3d4b629c5938",
        "drawings/dexterous_hand_revC_source.sc": "f7d77247abd066d6931fcbd0f1686812312d3eb04888066d8a2da8902bb600ba",
    }
    locked_ok = {}
    for rel, exp in locked_expected.items():
        got = sha256(ROOT / rel)
        locked_ok[rel] = got == exp
        if got != exp:
            problems.append(f"locked file changed: {rel}")
    checks["locked_hashes_ok"] = locked_ok
    checks["outputs"] = {
        p.name: p.stat().st_size
        for p in [PDF, SCDWG] + [DRAW / n for n in pngs]
        if p.exists()
    }
    checks["pass"] = not problems
    checks["problems"] = problems
    OUT.write_text(json.dumps(checks, indent=1, default=str))
    print(
        json.dumps(
            {
                k: checks[k]
                for k in (
                    "pass",
                    "word_overlap_total",
                    "word_overlaps_sheets_2_5",
                    "line_word_crossing_total",
                    "diagonal_leader_crossing_total",
                    "bom_item_count",
                    "bom_item_sum",
                    "bom_total_row",
                    "title_block_masses_pdf",
                    "title_block_masses_json",
                    "bom_total_row_padding_pt",
                    "title_block_zone_note_table",
                    "detail_notes_leading",
                    "sheet4_notes_clearance",
                    "mass_decomposition",
                    "problems",
                )
            },
            indent=1,
            default=str,
        )
    )
    return 0 if checks["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
