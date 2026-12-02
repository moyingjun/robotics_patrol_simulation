#!/usr/bin/env python3
"""Generate SVG previews of the B2-D gallery without launching Gazebo.

Outputs:
  preview/gallery_top.svg
  preview/gallery_shelf_front.svg
  preview/gallery_lineup.svg
  preview/gallery_pallet_stack.svg

The drawings are orthographic projections of reports/gallery_instances.json,
not renders. They are intended for design review and for checking placement.
"""
import json
import html
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def esc(s):
    return html.escape(str(s), quote=True)


def hexcolor(rgba):
    return "#" + "".join(f"{int(round(max(0.0, min(1.0, c)) * 255)):02x}" for c in rgba[:3])


def svg_open(w, h, title, subtitle=""):
    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        f'<rect width="{w}" height="{h}" fill="#f7f8fa"/>',
        f'<text x="24" y="32" font-family="Segoe UI, Arial, sans-serif" font-size="20" font-weight="700" fill="#1b2430">{esc(title)}</text>',
    ]
    if subtitle:
        out.append(f'<text x="24" y="54" font-family="Segoe UI, Arial, sans-serif" font-size="12" fill="#5a6675">{esc(subtitle)}</text>')
    return out


def svg_close(out):
    out.append("</svg>")
    return "\n".join(out)


def rect(x, y, w, h, fill, stroke="#2b3440", sw=1.0, opacity=1.0, rx=0):
    return (f'<rect x="{x:.2f}" y="{y:.2f}" width="{max(w,0.1):.2f}" height="{max(h,0.1):.2f}" '
            f'fill="{fill}" stroke="{stroke}" stroke-width="{sw}" opacity="{opacity}" rx="{rx}"/>')


def line(x1, y1, x2, y2, stroke="#2b3440", sw=1.0, dash=""):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    return f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}" stroke="{stroke}" stroke-width="{sw}"{d}/>'


def text(x, y, s, size=12, fill="#1b2430", anchor="start", weight="400"):
    return (f'<text x="{x:.2f}" y="{y:.2f}" font-family="Segoe UI, Arial, sans-serif" '
            f'font-size="{size}" fill="{fill}" text-anchor="{anchor}" font-weight="{weight}">{esc(s)}</text>')


def circle(cx, cy, r, fill="#ffffff", stroke="#2b3440", sw=1.0):
    return f'<circle cx="{cx:.2f}" cy="{cy:.2f}" r="{r:.2f}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>'


def polygon(points, fill, stroke="#2b3440", sw=1.0, opacity=1.0):
    pts = " ".join(f"{x:.2f},{y:.2f}" for x, y in points)
    return f'<polygon points="{pts}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" opacity="{opacity}"/>'


def plate(svg, cx, cy, plate_px, marker_size, plate_size, pattern):
    """White plate + dark frame + geometric ArUco pattern (front view)."""
    frame = plate_px * 1.05
    svg.append(rect(cx - frame / 2, cy - frame / 2, frame, frame, "#141414", "#141414", 0.5))
    svg.append(rect(cx - plate_px / 2, cy - plate_px / 2, plate_px, plate_px, "#f2f2f2", "#f2f2f2", 0.5))
    pat_px = plate_px * marker_size / plate_size
    mod = pat_px / 6.0
    x0 = cx - pat_px / 2.0
    y0 = cy - pat_px / 2.0
    for r in range(6):
        for c in range(6):
            if pattern[r][c]:
                svg.append(rect(x0 + c * mod, y0 + r * mod, mod, mod, "#050505", "#050505", 0.2))


def load():
    catalog = yaml.safe_load((ROOT / "config" / "sku_catalog.yaml").read_text(encoding="utf-8"))
    resolved = json.loads((ROOT / "reports" / "gallery_instances.json").read_text(encoding="utf-8"))
    patterns = json.loads((ROOT / "config" / "aruco_patterns.json").read_text(encoding="utf-8"))["ids"]
    skus = {s["sku_id"]: s for s in catalog["skus"]}
    return catalog, resolved, patterns, skus


def top_view(catalog, resolved, patterns, skus):
    scale = 70.0
    ox, oy = 80.0, 80.0
    w, h = 1500, 1160
    sx = lambda x: ox + (x + 8.0) * scale
    sy = lambda y: oy + (y + 7.0) * scale
    out = svg_open(w, h, "B2-D asset gallery — top view",
                   "World x -8..8 m, y -7..7 m; shelf front faces -x (left). Orthographic preview, not a render.")
    out.append(rect(sx(-8), sy(-7), 16 * scale, 14 * scale, "#e9ecef", "#9aa4b0", 1.2))
    # 1 m grid
    for i in range(-8, 9):
        out.append(line(sx(i), sy(-7), sx(i), sy(7), "#d4d9df", 0.6))
    for j in range(-7, 8):
        out.append(line(sx(-8), sy(j), sx(8), sy(j), "#d4d9df", 0.6))
    # back wall
    out.append(line(sx(2.0), sy(-7), sx(2.0), sy(7), "#7f8a96", 3.0))
    out.append(text(sx(2.05), sy(-6.7), "back wall x=+2.0", 10, "#5a6675"))
    # shelf footprint
    out.append(rect(sx(-0.5), sy(-0.6), 1.0 * scale, 1.2 * scale, "#cfd6dd", "#3a4652", 1.5))
    out.append(text(sx(-0.5), sy(-0.75), "SHELF", 11, "#1b2430", "start", "700"))
    # shelf boxes (top footprints)
    for inst in resolved["instances"]:
        if inst["group"] != "shelf":
            continue
        d = inst["dims"]
        x, y = inst["pose"][0], inst["pose"][1]
        col = hexcolor(skus[inst["sku"]]["color"]["rgba"])
        out.append(rect(sx(x - d["x"] / 2), sy(y - d["y"] / 2), d["x"] * scale, d["y"] * scale,
                        col, "#1b2430", 0.8, 0.95))
        # label edge on -x
        out.append(line(sx(x - d["x"] / 2) + 1, sy(y - d["y"] / 2) + 1,
                        sx(x - d["x"] / 2) + 1, sy(y + d["y"] / 2) - 1, "#f2f2f2", 2.0))
    for p in resolved["placards"]:
        out.append(rect(sx(-0.525), sy(p["pos_y"] - 0.146), 0.03 * scale, 0.292 * scale,
                        "#f2f2f2", "#1b2430", 0.8))
    # lineup
    out.append(text(sx(-3.8), sy(-3.35), "LINEUP (10 SKUs)", 11, "#1b2430", "start", "700"))
    for inst in resolved["instances"]:
        if inst["group"] != "lineup":
            continue
        d = inst["dims"]
        x, y = inst["pose"][0], inst["pose"][1]
        col = hexcolor(skus[inst["sku"]]["color"]["rgba"])
        out.append(rect(sx(x - d["x"] / 2), sy(y - d["y"] / 2), d["x"] * scale, d["y"] * scale,
                        col, "#1b2430", 0.8, 0.95))
        out.append(line(sx(x - d["x"] / 2) + 1, sy(y - d["y"] / 2) + 1,
                        sx(x - d["x"] / 2) + 1, sy(y + d["y"] / 2) - 1, "#f2f2f2", 2.0))
        out.append(text(sx(x), sy(y + d["y"] / 2) + 12, f"M{inst['marker_id']}", 8, "#5a6675", "middle"))
    # pallet
    pallet = [i for i in resolved["instances"] if i["group"] == "pallet"]
    if pallet:
        base_x = pallet[0]["pose"][0] - pallet[0]["placement"]["offset"][0]
        base_y = pallet[0]["pose"][1] - pallet[0]["placement"]["offset"][1]
        out.append(rect(sx(base_x - 0.6), sy(base_y - 0.5), 1.2 * scale, 1.0 * scale,
                        "#9f7d4f", "#2b3440", 1.2))
        out.append(text(sx(base_x - 0.6), sy(base_y - 0.62), "PALLET 1.2 x 1.0", 10, "#1b2430", "start", "700"))
        for inst in pallet:
            d = inst["dims"]
            x, y = inst["pose"][0], inst["pose"][1]
            col = hexcolor(skus[inst["sku"]]["color"]["rgba"])
            out.append(rect(sx(x - d["x"] / 2), sy(y - d["y"] / 2), d["x"] * scale, d["y"] * scale,
                            col, "#1b2430", 0.8, 0.95))
            out.append(text(sx(x), sy(y + d["y"] / 2) + 9, f"M{inst['marker_id']}", 8, "#5a6675", "middle"))
    # stacks
    for gid in ("stack_a", "stack_d"):
        items = [i for i in resolved["instances"] if i["group"] == "stack_demo"
                 and i["placement"].get("group") == gid]
        if not items:
            continue
        items.sort(key=lambda i: i["placement"]["layer"])
        top = items[-1]
        d = top["dims"]
        x, y = top["pose"][0], top["pose"][1]
        col = hexcolor(skus[top["sku"]]["color"]["rgba"])
        out.append(rect(sx(x - d["x"] / 2), sy(y - d["y"] / 2), d["x"] * scale, d["y"] * scale,
                        col, "#1b2430", 1.0, 0.95))
        out.append(text(sx(x), sy(y - d["y"] / 2) - 4, f"{gid} x{len(items)}", 9, "#1b2430", "middle", "700"))
    # cameras
    for name, cx, cy, label in (
        ("overview", -7.5, 0.0, "CAM overview"),
        ("shelf", -3.0, 0.0, "CAM shelf"),
    ):
        out.append(circle(sx(cx), sy(cy), 5, "#ffffff", "#1b2430", 1.2))
        out.append(polygon([(sx(cx), sy(cy)), (sx(cx + 1.2), sy(cy - 0.8)), (sx(cx + 1.2), sy(cy + 0.8))],
                           "#2f6f9f", "#2f6f9f", 0.5, 0.25))
        out.append(text(sx(cx) + 8, sy(cy) - 8, label, 9, "#1b2430", "start", "700"))
    # legend
    lx, ly = 1220, 110
    out.append(text(lx, ly, "SKU palette / marker", 14, "#1b2430", "start", "700"))
    for idx, s in enumerate(catalog["skus"]):
        y = ly + 26 + idx * 32
        out.append(rect(lx, y - 12, 22, 16, hexcolor(s["color"]["rgba"]), "#1b2430", 0.8))
        out.append(text(lx + 30, y, s["sku_id"], 11, "#1b2430"))
        out.append(text(lx + 30, y + 12, f"M{s['label']['marker_id']}  {s['color']['name']}", 9, "#5a6675"))
    out.append(text(lx, ly + 26 + 10 * 32 + 8,
                    "M = ArUco marker ID", 9, "#5a6675"))
    out.append(text(24, h - 24,
                    "Shelf boxes are shown at their real footprints; the white tick is the -x label edge.",
                    10, "#5a6675"))
    return svg_close(out)


def shelf_front(catalog, resolved, patterns, skus):
    scale = 260.0
    ox, oy = 90.0, 90.0
    y_min, y_max, z_max = -0.72, 0.72, 2.80
    w, h = 980, 960
    sx = lambda y: ox + (y - y_min) * scale
    sy = lambda z: oy + (z_max - z) * scale
    out = svg_open(w, h, "B2-D shelf bay — front view",
                   "1.2 m bay, 3 levels; deck tops 0.43 / 1.33 / 2.23 m. View looks +x; labels face -x.")
    # posts / plinth / decks
    out.append(rect(sx(-0.5), sy(0.40), 1.0 * scale, 0.40 * scale, "#30363d", "#1b2430", 1.0))
    for y in (-0.56, 0.56):
        out.append(rect(sx(y - 0.04), sy(2.20), 0.08 * scale, 2.20 * scale, "#4b545e", "#1b2430", 1.0))
    for i, z in enumerate((0.43, 1.33, 2.23)):
        out.append(rect(sx(-0.58), sy(z), 1.16 * scale, 0.03 * scale, "#aeb7c0", "#1b2430", 0.8))
        out.append(text(sx(-0.70), sy(z) + 4, f"L{i}  {z:.2f} m", 10, "#5a6675", "end"))
    # boxes + placard
    for inst in resolved["instances"]:
        if inst["group"] != "shelf":
            continue
        d = inst["dims"]
        x, y, z = inst["pose"][:3]
        col = hexcolor(skus[inst["sku"]]["color"]["rgba"])
        out.append(rect(sx(y - d["y"] / 2), sy(z + d["z"] / 2), d["y"] * scale, d["z"] * scale,
                        col, "#1b2430", 1.0))
        s = skus[inst["sku"]]
        plate_px = (s["label"]["marker_size_m"] + 2 * s["label"]["plate_margin_m"]) * scale
        plate(out, sx(y), sy(z), plate_px, s["label"]["marker_size_m"],
              s["label"]["marker_size_m"] + 2 * s["label"]["plate_margin_m"],
              patterns[str(inst["marker_id"])])
        out.append(text(sx(y), sy(z + d["z"] / 2) + 12, f"M{inst['marker_id']}", 9, "#1b2430", "middle", "700"))
    for p in resolved["placards"]:
        y = p["pos_y"]
        out.append(line(sx(y), sy(0.44), sx(y), sy(0.56), "#30363d", 3.0))
        plate(out, sx(y), sy(0.56), 0.28 * scale, 0.24, 0.28, patterns[str(p["marker_id"])])
        out.append(text(sx(y), sy(0.56) + 54, f"EMPTY M{p['marker_id']}", 9, "#b23b3b", "middle", "700"))
    # legend table
    lx = 520
    out.append(text(lx, 104, "Shelf contents", 14, "#1b2430", "start", "700"))
    rows = [i for i in resolved["instances"] if i["group"] == "shelf"]
    rows.sort(key=lambda i: (i["placement"]["level"], i["placement"]["pos_y"], i["placement"]["layer"]))
    for idx, inst in enumerate(rows):
        y = 132 + idx * 34
        out.append(rect(lx, y - 14, 18, 16, hexcolor(skus[inst["sku"]]["color"]["rgba"]), "#1b2430", 0.8))
        out.append(text(lx + 26, y, f"L{inst['placement']['level']}  y={inst['placement']['pos_y']:+.2f}  "
                                    f"{inst['sku']}  M{inst['marker_id']}", 10, "#1b2430"))
    py = 132 + len(rows) * 34
    for p in resolved["placards"]:
        out.append(rect(lx, py - 14, 18, 16, "#f2f2f2", "#1b2430", 0.8))
        out.append(text(lx + 26, py, f"L{p['level']}  y={p['pos_y']:+.2f}  EMPTY placard  M{p['marker_id']}", 10, "#b23b3b"))
        py += 34
    out.append(text(lx, py + 12, "M = marker ID; white plate = ArUco pattern + 20 mm quiet zone.", 9, "#5a6675"))
    out.append(text(lx, py + 30, "L1/L2 are display-only; only L0 is in the W2.41 observation band.", 9, "#5a6675"))
    out.append(text(24, h - 24, "Front elevation; boxes are dynamic models resting on the deck/beam.", 10, "#5a6675"))
    return svg_close(out)


def lineup_front(catalog, resolved, patterns, skus):
    scale = 190.0
    ox, oy = 80.0, 80.0
    y_min, y_max, z_max = -3.35, 3.35, 0.62
    w, h = 1500, 430
    sx = lambda y: ox + (y - y_min) * scale
    sy = lambda z: oy + (z_max - z) * scale
    out = svg_open(w, h, "B2-D SKU lineup — front view",
                   "One instance per SKU, markers 10-19, labels face -x. Orthographic preview.")
    out.append(line(sx(-3.35), sy(0), sx(3.35), sy(0), "#2b3440", 2.0))
    for inst in resolved["instances"]:
        if inst["group"] != "lineup":
            continue
        d = inst["dims"]
        x, y, z = inst["pose"][:3]
        s = skus[inst["sku"]]
        col = hexcolor(s["color"]["rgba"])
        out.append(rect(sx(y - d["y"] / 2), sy(z + d["z"] / 2), d["y"] * scale, d["z"] * scale,
                        col, "#1b2430", 1.0))
        plate_px = (s["label"]["marker_size_m"] + 2 * s["label"]["plate_margin_m"]) * scale
        plate(out, sx(y), sy(z), plate_px, s["label"]["marker_size_m"],
              s["label"]["marker_size_m"] + 2 * s["label"]["plate_margin_m"],
              patterns[str(inst["marker_id"])])
        out.append(text(sx(y), sy(0) + 18, inst["sku"].replace("SKU-", ""), 10, "#1b2430", "middle", "700"))
        out.append(text(sx(y), sy(0) + 32, f"M{inst['marker_id']}  {s['color']['name']}", 9, "#5a6675", "middle"))
    out.append(text(24, h - 24, "Box heights differ (0.20-0.45 m); the floor line is z=0.001.", 10, "#5a6675"))
    return svg_close(out)


def pallet_stack(catalog, resolved, patterns, skus):
    w, h = 980, 560
    out = svg_open(w, h, "B2-D pallet and stack demos",
                   "Left: pallet top view. Right: free-floor stacks (front view).")
    # pallet top view
    scale = 230.0
    ox, oy = 80.0, 110.0
    out.append(text(ox, oy - 20, "PALLET 1.2 x 1.0 m — top view", 13, "#1b2430", "start", "700"))
    out.append(rect(ox, oy, 1.2 * scale, 1.0 * scale, "#9f7d4f", "#2b3440", 1.5))
    for inst in resolved["instances"]:
        if inst["group"] != "pallet":
            continue
        d = inst["dims"]
        # use the pallet-relative offset directly
        px = ox + (0.6 + inst["placement"]["offset"][0]) * scale
        py = oy + (0.5 + inst["placement"]["offset"][1]) * scale
        col = hexcolor(skus[inst["sku"]]["color"]["rgba"])
        out.append(rect(px - d["x"] * scale / 2, py - d["y"] * scale / 2,
                        d["x"] * scale, d["y"] * scale, col, "#1b2430", 1.0))
        out.append(text(px, py + 4, f"M{inst['marker_id']}", 10, "#1b2430", "middle", "700"))
    out.append(text(ox, oy + 1.0 * scale + 22, "4 x SKU-D-4001, 2x2, 40 mm gaps; markers 26-29.", 10, "#5a6675"))
    # stacks
    sx0, sy0 = 560.0, 110.0
    scale2 = 300.0
    out.append(text(sx0, sy0 - 20, "FREE-FLOOR STACKS — front view", 13, "#1b2430", "start", "700"))
    out.append(line(sx0, sy0 + 0.62 * scale2, sx0 + 2.2 * scale2, sy0 + 0.62 * scale2, "#2b3440", 2.0))
    for gid, ax in (("stack_a", 0.0), ("stack_d", 1.1)):
        items = [i for i in resolved["instances"] if i["group"] == "stack_demo"
                 and i["placement"].get("group") == gid]
        items.sort(key=lambda i: i["placement"]["layer"])
        if not items:
            continue
        for inst in items:
            d = inst["dims"]
            y = inst["pose"][1]
            z = inst["pose"][2]
            col = hexcolor(skus[inst["sku"]]["color"]["rgba"])
            left = sx0 + ax * scale2 - d["y"] * scale2 / 2 + 0.6 * scale2
            top = sy0 + (0.62 - (z + d["z"] / 2)) * scale2
            out.append(rect(left, top, d["y"] * scale2, d["z"] * scale2, col, "#1b2430", 1.0))
            s = skus[inst["sku"]]
            plate_px = (s["label"]["marker_size_m"] + 2 * s["label"]["plate_margin_m"]) * scale2
            # front view centres the plate on the box
            plate(out, left + d["y"] * scale2 / 2, top + d["z"] * scale2 / 2, plate_px,
                  s["label"]["marker_size_m"], s["label"]["marker_size_m"] + 2 * s["label"]["plate_margin_m"],
                  patterns[str(inst["marker_id"])])
            out.append(text(left + d["y"] * scale2 / 2, top + d["z"] * scale2 / 2 + 4,
                            f"M{inst['marker_id']}", 8, "#1b2430", "middle", "700"))
        top_inst = items[-1]
        out.append(text(sx0 + ax * scale2 + 0.6 * scale2, sy0 + 0.62 * scale2 + 18,
                        f"{gid} x{len(items)}", 10, "#1b2430", "middle", "700"))
    out.append(text(24, h - 24, "Stack limits come from sku_catalog.yaml max_stack (0.78 m shelf clearance).", 10, "#5a6675"))
    return svg_close(out)


def main():
    catalog, resolved, patterns, skus = load()
    (ROOT / "preview").mkdir(exist_ok=True)
    files = {
        "gallery_top.svg": top_view(catalog, resolved, patterns, skus),
        "gallery_shelf_front.svg": shelf_front(catalog, resolved, patterns, skus),
        "gallery_lineup.svg": lineup_front(catalog, resolved, patterns, skus),
        "gallery_pallet_stack.svg": pallet_stack(catalog, resolved, patterns, skus),
    }
    for name, content in files.items():
        (ROOT / "preview" / name).write_text(content, encoding="utf-8")
        print("wrote", ROOT / "preview" / name)


if __name__ == "__main__":
    main()
