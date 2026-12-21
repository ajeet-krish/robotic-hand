#!/usr/bin/env python3
"""Automated QA gate for the Rev C four-sheet engineering drawing package.

Checks the exported vector PDF with pdfplumber:
  - 0 character overlaps across all 4 sheets (significant glyph-box overlap)
  - 0 text tokens overflowing outside the inner border or the Sheet 1 BOM box
  - 0 blank-after-colon GD&T notes
  - exact mass consistency between Sheet 1 BOM rows/total, Sheet 1 title block,
    Sheet 2 palm_frame mass, and the Sheet 4 44.59 g thumb stack mass.
"""

from __future__ import annotations

import json
import re
import sys
import zipfile
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path

import pdfplumber

ROOT = Path(__file__).resolve().parent.parent
PDF = ROOT / "drawings" / "dexterous_hand_revC_drawings.pdf"
SCDWG = ROOT / "drawings" / "dexterous_hand_revC.scdwg"
AUDIT = ROOT / "audit" / "revC_sweep_verification.json"

MM = 72.0 / 25.4
PAGE_W = 420.0
PAGE_H = 297.0
INNER = (10.0, 10.0, 410.0, 287.0)  # x0, ytop, x1, ybottom in mm
OVERLAP_FRACTION = 0.15  # significant glyph-box overlap threshold


def r2(x) -> Decimal:
    return Decimal(str(x)).quantize(Decimal("0.01"), rounding=ROUND_HALF_UP)


def load_drawing_json() -> dict:
    with zipfile.ZipFile(SCDWG) as zf:
        return json.loads(zf.read("drawing.json"))


def char_list(page):
    return [c for c in page.chars if c["text"].strip()]


def visual_box(c, page):
    """Approximate rendered glyph box in PDF points from its text baseline.

    The exporter writes text with the baseline in c["matrix"][5]; using the
    cap-height and descent share of the font size gives the visible ink box.
    """
    x0 = c["x0"]
    x1 = c["x1"]
    f = c["matrix"][5]
    size_pt = c["size"]
    baseline_top = page.height - f
    cap = 0.70 * size_pt
    desc = 0.20 * size_pt
    return (x0, baseline_top - cap, x1, baseline_top + desc)


def check_overlaps(pdf):
    results = []
    total = 0
    for pi, page in enumerate(pdf.pages, start=1):
        chars = char_list(page)
        boxes = []
        for c in chars:
            bx0, by0, bx1, by1 = visual_box(c, page)
            boxes.append(
                (
                    bx0,
                    by0,
                    bx1,
                    by1,
                    (bx1 - bx0) * (by1 - by0),
                    c["text"],
                )
            )
        count = 0
        worst = 0.0
        examples = []
        for i in range(len(boxes)):
            ax0, ay0, ax1, ay1, aa, at = boxes[i]
            if aa <= 0:
                continue
            for j in range(i + 1, len(boxes)):
                bx0, by0, bx1, by1, ba, bt = boxes[j]
                if ba <= 0:
                    continue
                x0 = max(ax0, bx0)
                x1 = min(ax1, bx1)
                if x1 <= x0:
                    continue
                y0 = max(ay0, by0)
                y1 = min(ay1, by1)
                if y1 <= y0:
                    continue
                frac = (x1 - x0) * (y1 - y0) / min(aa, ba)
                if frac > OVERLAP_FRACTION:
                    count += 1
                    worst = max(worst, frac)
                    if len(examples) < 5:
                        examples.append(
                            (
                                round(frac, 2),
                                at,
                                bt,
                                round(ax0 / MM, 1),
                                round(ay0 / MM, 1),
                            )
                        )
        total += count
        results.append(
            {
                "page": pi,
                "overlaps": count,
                "worst_fraction": round(worst, 3),
                "examples": examples,
            }
        )
    return total, results


def is_zone_label(c) -> bool:
    x0 = c["x0"] / MM
    x1 = c["x1"] / MM
    y0 = c["top"] / MM
    y1 = c["bottom"] / MM
    if c["text"] not in "12345678ABCDEF":
        return False
    cx = (x0 + x1) / 2.0
    cy = (y0 + y1) / 2.0
    # Border-grid zone labels sit in the 5 mm band about the inner frame
    # (their font boxes can extend a few millimetres inside the frame line).
    top_bottom_x = any(abs(cx - (35.0 + 50.0 * k)) < 3.0 for k in range(8))
    in_top_band = top_bottom_x and (cy < 17.0 or cy > 280.0)
    in_side_band = c["text"] in "ABCDEF" and (cx < 12.0 or cx > 408.0)
    return in_top_band or in_side_band


def check_overflow(pdf, drawing):
    results = []
    total = 0
    # BOM box from the drawing symbols (placed BOM_S1_A/B/C)
    pieces = {s["name"]: s for s in drawing["symbols"]}
    placements = {p["symbol"]: p for p in drawing["placed_symbols"]}
    bom_x0 = 1e9
    bom_x1 = -1e9
    bom_y0 = 1e9
    bom_y1 = -1e9
    for nm in ("BOM_S1_A", "BOM_S1_B", "BOM_S1_C"):
        if nm not in pieces:
            continue
        sym = pieces[nm]
        p = placements[sym["id"]]
        px, py = p["at"]
        for piece in sym["pieces"]:
            if "stroke" in piece:
                for seg in piece["stroke"]["path"]:
                    if seg.get("type") == "line":
                        for pt in (seg["a"], seg["b"]):
                            x = px + pt[0]
                            y = py + pt[1]
                            bom_x0 = min(bom_x0, x)
                            bom_x1 = max(bom_x1, x)
                            bom_y0 = min(bom_y0, y)
                            bom_y1 = max(bom_y1, y)
    bom_box = (bom_x0, PAGE_H - bom_y1, bom_x1, PAGE_H - bom_y0)  # top-down mm

    for pi, page in enumerate(pdf.pages, start=1):
        outside = []
        bom_out = []
        total_row_ok = True
        for c in char_list(page):
            if is_zone_label(c):
                continue
            bx0, by0, bx1, by1 = visual_box(c, page)
            x0 = bx0 / MM
            x1 = bx1 / MM
            y0 = by0 / MM
            y1 = by1 / MM
            if c["text"] in "A3" and x0 < 20.0 and y0 > 287.0:
                continue  # sheet-size mark in the border band
            tol = 0.35
            if (
                x0 < INNER[0] - tol
                or x1 > INNER[2] + tol
                or y0 < INNER[1] - tol
                or y1 > INNER[3] + tol
            ):
                outside.append(
                    (c["text"], round(x0, 1), round(y0, 1), round(x1, 1), round(y1, 1))
                )
            if pi == 1:
                cx = (x0 + x1) / 2.0
                cy = (y0 + y1) / 2.0
                if (
                    bom_box[0] - 3 <= cx <= bom_box[2] + 3
                    and bom_box[1] - 3 <= cy <= bom_box[3] + 3
                ):
                    if (
                        x0 < bom_box[0] - tol
                        or x1 > bom_box[2] + tol
                        or y0 < bom_box[1] - tol
                        or y1 > bom_box[3] + tol
                    ):
                        bom_out.append(
                            (
                                c["text"],
                                round(x0, 1),
                                round(y0, 1),
                                round(x1, 1),
                                round(y1, 1),
                            )
                        )
        results.append(
            {
                "page": pi,
                "outside_border": len(outside),
                "outside_bom": len(bom_out),
                "examples_border": outside[:5],
                "examples_bom": bom_out[:5],
            }
        )
        total += len(outside) + len(bom_out)
    return total, results, bom_box


def check_blank_colon_notes(drawing):
    bad = []
    # gather all note and symbol text
    texts = []
    for n in drawing.get("notes", []):
        for part in n.get("content", []):
            if "text" in part:
                texts.append(("note:" + n["id"], part["text"]))
    for s in drawing.get("symbols", []):
        for piece in s.get("pieces", []):
            if "text" in piece and piece["text"].get("content"):
                txt = "".join(p.get("text", "") for p in piece["text"]["content"])
                texts.append(("symbol:" + s.get("name", s["id"]), txt))
    gdt_words = re.compile(
        r"(?i)(position|coaxiality|flatness|perpendicularity|parallelism|true position|"
        r"tolerance|clearance|datum|offset|axis|pitch|proud|runout|concentricity)"
    )
    for src, txt in texts:
        for line in txt.split("\n"):
            s = line.strip()
            if not s:
                continue
            if gdt_words.search(s) and re.search(r":\s*$", s):
                if s.upper().endswith("GENERAL NOTES:"):
                    continue
                bad.append((src, s[:90]))
    return bad


def extract_title_block_mass(page, label="Mass"):
    words = page.extract_words()
    label_words = [
        w
        for w in words
        if w["text"].strip().lower() == label.lower() and w["top"] / MM > 235.0
    ]
    if not label_words:
        return None
    label_word = max(label_words, key=lambda w: w["x0"])
    best = None
    best_d = 1e9
    for w in words:
        if re.match(r"^\d+\.\d+$", w["text"]):
            dx = (w["x0"] - label_word["x0"]) / MM
            dy = (w["top"] - label_word["top"]) / MM
            if -25 < dx < 40 and -25 < dy < 25:
                d = (dx * dx + dy * dy) ** 0.5
                if d < best_d:
                    best_d = d
                    best = float(w["text"])
    return best


def check_masses(pdf, drawing):
    audit = json.loads(AUDIT.read_text())
    # Parse the Sheet 1 BOM from the PDF words using column geometry.
    page = pdf.pages[0]
    words = page.extract_words()
    # BOM column x starts (mm): sheet placement + local column
    total_col_x = 340.03
    rows = []
    total_row_val = None
    # group words by y
    by_y = {}
    for w in words:
        x0 = w["x0"] / MM
        if abs(x0 - total_col_x) < 2.5 and 140 < w["top"] / MM < 225:
            key = round(w["top"] / MM, 1)
            by_y.setdefault(key, []).append(w)
    for key in sorted(by_y):
        ws = sorted(by_y[key], key=lambda z: z["x0"])
        for w in ws:
            m = re.match(r"^(\d+\.\d+)$", w["text"])
            if m:
                rows.append((key, float(m.group(1))))
    # separate item totals (18) and total row: total row is the one matching label line
    total_line_y = None
    for w in words:
        if (
            w["text"] in ("TOTAL",)
            and 150 < w["x0"] / MM < 180
            and 215 < w["top"] / MM < 225
        ):
            total_line_y = round(w["top"] / MM, 1)
            break
    item_totals = []
    for y, val in rows:
        if total_line_y is not None and abs(y - total_line_y) < 2.5:
            total_row_val = val
        else:
            item_totals.append(val)
    # title block masses from PDF pages
    masses_tb = {
        1: extract_title_block_mass(pdf.pages[0]),
        2: extract_title_block_mass(pdf.pages[1]),
        3: extract_title_block_mass(pdf.pages[2]),
        4: extract_title_block_mass(pdf.pages[3]),
    }
    # drawing JSON title block masses
    sheets = {s["id"]: s for s in drawing["sheets"]}
    tb_json = {}
    for i, sid in enumerate(
        ("cr1q8p62wwq4t", "bamdd10yzvw04", "489mmw03y813h", "dpd3kzsbrff2a"), start=1
    ):
        m = re.search(r"([0-9]+\.[0-9]+)", sheets[sid]["title_block_overrides"]["mass"])
        tb_json[i] = float(m.group(1)) if m else None

    item_sum = Decimal(str(round(sum(item_totals), 2)))
    thumb_rows = item_totals[11:18] if len(item_totals) >= 18 else []
    thumb_sum = Decimal(str(round(sum(thumb_rows), 2))) if thumb_rows else Decimal("0")
    palm_row = Decimal(str(item_totals[0])) if item_totals else Decimal("0")
    pdf_bom_total = Decimal(str(total_row_val)) if total_row_val is not None else None
    tb1 = Decimal(str(masses_tb[1])) if masses_tb[1] is not None else None
    tb2 = Decimal(str(masses_tb[2])) if masses_tb[2] is not None else None
    tb4 = Decimal(str(masses_tb[4])) if masses_tb[4] is not None else None
    audit_palm = r2(audit["palm_frame_static"]["mass_g"])

    checks = {
        "bom_item_count": len(item_totals),
        "bom_item_sum": str(item_sum),
        "bom_total_row": str(pdf_bom_total),
        "sheet1_title_block_mass": str(tb1),
        "sheet2_palm_mass": str(tb2),
        "sheet4_thumb_mass": str(tb4),
        "bom_item1_palm_total": str(palm_row),
        "bom_thumb_rows_12_18_sum": str(thumb_sum),
        "audit_palm_mass": str(audit_palm),
        "pdf_title_block_masses": masses_tb,
        "json_title_block_masses": tb_json,
        "pass": False,
        "problems": [],
    }
    problems = checks["problems"]
    if len(item_totals) != 18:
        problems.append(f"expected 18 BOM item totals, parsed {len(item_totals)}")
    if pdf_bom_total is None:
        problems.append("could not parse BOM total row")
    if tb1 is None or tb2 is None or tb4 is None:
        problems.append("could not parse one of the title block masses")
    if not problems:
        if item_sum != pdf_bom_total:
            problems.append(f"BOM row sum {item_sum} != BOM total row {pdf_bom_total}")
        if pdf_bom_total != tb1:
            problems.append(
                f"BOM total row {pdf_bom_total} != Sheet 1 title block {tb1}"
            )
        if palm_row != tb2:
            problems.append(
                f"BOM item 1 palm total {palm_row} != Sheet 2 palm mass {tb2}"
            )
        if thumb_sum != tb4:
            problems.append(
                f"BOM thumb rows 12..18 sum {thumb_sum} != Sheet 4 mass {tb4}"
            )
        if palm_row != audit_palm:
            problems.append(
                f"BOM item 1 palm {palm_row} != audit palm_frame mass {audit_palm}"
            )
        if tb4 != Decimal("44.59"):
            problems.append(f"Sheet 4 thumb stack mass {tb4} != 44.59 g")
    checks["pass"] = len(problems) == 0
    return checks


def main():
    if not PDF.exists() or not SCDWG.exists():
        print("missing Rev C PDF or scdwg", file=sys.stderr)
        sys.exit(2)
    pdf = pdfplumber.open(PDF)
    drawing = load_drawing_json()

    overlap_total, overlap_results = check_overlaps(pdf)
    overflow_total, overflow_results, bom_box = check_overflow(pdf, drawing)
    blank_colon = check_blank_colon_notes(drawing)
    masses = check_masses(pdf, drawing)

    report = {
        "pdf": str(PDF.relative_to(ROOT)),
        "pages": len(pdf.pages),
        "character_overlaps": {
            "count": overlap_total,
            "threshold_fraction": OVERLAP_FRACTION,
            "pages": overlap_results,
        },
        "text_overflow": {
            "count": overflow_total,
            "inner_border_mm": INNER,
            "bom_box_mm": [round(v, 3) for v in bom_box],
            "pages": overflow_results,
        },
        "blank_after_colon_gdt_notes": {
            "count": len(blank_colon),
            "items": blank_colon,
        },
        "masses": masses,
        "pass": (
            overlap_total == 0
            and overflow_total == 0
            and len(blank_colon) == 0
            and masses["pass"]
        ),
    }
    out = ROOT / "audit" / "revC_drawings_qa.json"
    out.write_text(json.dumps(report, indent=1))
    print(json.dumps(report, indent=1))
    sys.exit(0 if report["pass"] else 1)


if __name__ == "__main__":
    main()
