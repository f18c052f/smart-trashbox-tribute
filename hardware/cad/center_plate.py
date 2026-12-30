"""中央板と、その型紙。3 台のブラケットを 1 枚の板で留める。

    uv run python center_plate.py   → stl/center-template.stl、fig/center-layout.svg、fig/center-template.svg を書き出し、検査する

型紙（厚さ 2mm、穴と印だけ）を先に刷って部品を当て、合っていたら中央板（厚さ 6mm）を刷る。

"""

import math
import sys
from pathlib import Path

from build123d import (
    Align, BuildPart, BuildSketch, Compound, CounterBoreHole, ExportSVG, Face, Hole, LineType, Location,
    Locations, Mode, Plane, Rectangle, RectangleRounded, Text, Wire, export_stl, extrude,
)

import params as P

HERE = Path(__file__).parent
FONT = "Meiryo"
ENGRAVE = 0.4  # 彫る深さ
GROOVE = 0.8  # 輪郭の溝の幅


# --- 位置 -------------------------------------------------------------------------
def at(deg, a, p=0.0):
    """輪の向き deg の座標（a = 中心から外へ、p = 横）→ ロボットの座標 (x, y)。"""
    t = math.radians(deg)
    return (a * math.cos(t) - p * math.sin(t), a * math.sin(t) + p * math.cos(t))


def lrect(deg, a0, a1, p0, p1):
    return [at(deg, a0, p0), at(deg, a1, p0), at(deg, a1, p1), at(deg, a0, p1)]


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


R0 = P.INNER_ROW_R  # 内側の列の穴
FLANGE_A = (R0 - P.FLANGE_BACK, R0 + P.HOLE_AX + P.FLANGE_BACK)  # フランジ（中心からの距離）
MOTOR_A = (R0 - P.MOTOR_BACK_MAX, FLANGE_A[1])  # モータの胴（後ろの端 → 立ち上がり）
HALF = P.PLATE_SIZE / 2


def bracket_holes(i):
    d = P.WHEEL_DEG[i]
    return [at(d, R0 + a, p) for a in (0.0, P.HOLE_AX) for p in (-P.HOLE_TAN / 2, P.HOLE_TAN / 2)]


def shapes():
    """上から見た外形（図と検査に使う）。"""
    s = {}
    for i, d in P.WHEEL_DEG.items():
        s[f"flange{i}"] = lrect(d, *FLANGE_A, -P.FLANGE_W / 2, P.FLANGE_W / 2)
        s[f"motor{i}"] = lrect(d, *MOTOR_A, -P.MOTOR_D / 2, P.MOTOR_D / 2)
        s[f"wheel{i}"] = lrect(d, P.R - P.WHEEL_W / 2, P.R + P.WHEEL_W / 2, -P.WHEEL_D / 2, P.WHEEL_D / 2)
    s["board"] = rect(-P.BOARD_W / 2, -P.BOARD_H / 2, P.BOARD_W / 2, P.BOARD_H / 2)
    s["tray"] = rect(-P.TRAY_X, P.TRAY_Y[1], P.TRAY_X, P.TRAY_Y[0])
    sw = at(P.SW1_DEG, P.SW1_R)
    s["sw1"] = lrect(P.SW1_DEG, P.SW1_R - 12, P.SW1_R + 12, -25, 25)
    s["sw1c"] = [sw]
    return s


# --- 形 ---------------------------------------------------------------------------
def engrave_ring(part_builder_t, poly_center, w, h, angle):
    """幅 GROOVE の四角い輪郭の溝を、上の面に彫る。"""
    # 関数の中で作った下書きは、外の BuildPart へ自動では渡らない（build123d の決まり）ので、明示して渡す
    with BuildSketch(Plane.XY.offset(part_builder_t)) as sk:
        with Locations(Location((*poly_center, 0), (0, 0, angle))):
            Rectangle(w + GROOVE, h + GROOVE)
            Rectangle(w - GROOVE, h - GROOVE, mode=Mode.SUBTRACT)
    extrude(sk.sketch, amount=-ENGRAVE, mode=Mode.SUBTRACT)


def engrave_text(t, xy, s, size, angle=0.0):
    with BuildSketch(Plane.XY.offset(t)) as sk:
        with Locations(xy):
            Text(s, size, font=FONT, rotation=angle, align=(Align.CENTER, Align.CENTER))
    extrude(sk.sketch, amount=-ENGRAVE, mode=Mode.SUBTRACT)


def center_plate(t, template):
    with BuildPart() as p:
        with BuildSketch():
            RectangleRounded(P.PLATE_SIZE, P.PLATE_SIZE, P.PLATE_CORNER_R)
        extrude(amount=t)
        # ブラケットの穴 12（中央板は頭を沈める）
        holes = [h for i in P.WHEEL_DEG for h in bracket_holes(i)]
        with Locations(*[(x, y, t) for x, y in holes]):
            if template:
                Hole(radius=P.M3_CLEAR / 2, depth=t)
            else:
                CounterBoreHole(radius=P.M3_CLEAR / 2, counter_bore_radius=P.HEAD_D / 2, counter_bore_depth=P.CBORE_DEPTH, depth=t)
        # 線の穴、柱、電池の受け
        with Locations(*[(x, y, t) for x, y in P.WIRE_HOLES]):
            Hole(radius=P.WIRE_HOLE_D / 2, depth=t)
        with Locations(*[(x, y, t) for x, y in P.POSTS + P.TRAY_BOLTS]):
            Hole(radius=P.M3_CLEAR / 2, depth=t)
        # 印（輪郭の溝と文字）
        engrave_ring(t, (0, 0), P.BOARD_W, P.BOARD_H, 0)
        engrave_text(t, (0, 8), "基板", 6)
        engrave_text(t, (0, -2), "（部品面が上）", 3.5)
        engrave_text(t, (33, 62), "USB ↑", 4)
        for i, d in P.WHEEL_DEG.items():
            mid = (FLANGE_A[0] + FLANGE_A[1]) / 2
            engrave_ring(t, at(d, mid), FLANGE_A[1] - FLANGE_A[0], P.FLANGE_W, d)
            engrave_text(t, at(d, R0 + P.HOLE_AX / 2), f"輪{i} → ホイール", 3.5, d)
        tray_y1 = -HALF + 6  # 縁の手前で止める（縁との間に細い樹脂を残さない）
        engrave_ring(t, (0, (P.TRAY_Y[0] + tray_y1) / 2), 2 * P.TRAY_X, P.TRAY_Y[0] - tray_y1, 0)
        engrave_text(t, (0, -63), "電池", 4)
        engrave_text(t, (0, -69), "（板の下）", 3)
        engrave_text(t, (-62, 2), "モータの線", 3.5)
        engrave_text(t, (62, 2), "エンコーダの線", 3.5)
        engrave_text(t, (-52, -80), "SW1 ↙", 3.5)
    return p.part


# --- 検査 -------------------------------------------------------------------------
def face(poly):
    return Face(Wire.make_polygon([(x, y, 0) for x, y in poly], close=True))


def circ(c, r, n=24):
    return [(c[0] + r * math.cos(2 * math.pi * k / n), c[1] + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def edge_dist(x, y):
    a, b, c = abs(x), abs(y), HALF - P.PLATE_CORNER_R
    if a > c and b > c:
        return P.PLATE_CORNER_R - math.hypot(a - c, b - c)
    return min(HALF - a, HALF - b)


def check():
    errs, notes = [], []
    S = shapes()
    F = {k: face(v) for k, v in S.items() if len(v) > 2}
    holes = {f"輪{i}の穴{k}": (h, P.M3_CLEAR / 2) for i in P.WHEEL_DEG for k, h in enumerate(bracket_holes(i))}
    holes |= {f"線の穴{k}": (h, P.WIRE_HOLE_D / 2) for k, h in enumerate(P.WIRE_HOLES)}
    holes |= {f"柱{k}": (h, P.M3_CLEAR / 2) for k, h in enumerate(P.POSTS)}
    holes |= {f"電池の受け{k}": (h, P.M3_CLEAR / 2) for k, h in enumerate(P.TRAY_BOLTS)}
    # 1. 穴が縁から離れているか
    for name, (c, r) in holes.items():
        e = edge_dist(*c) - r
        if e < P.EDGE_MIN - P.M3_CLEAR / 2:
            errs.append(f"{name} が板の縁に近い（穴の縁から {e:.1f}mm）")
    # 2. 穴どうし
    items = list(holes.items())
    for a in range(len(items)):
        for b in range(a + 1, len(items)):
            (na, (ca, ra)), (nb, (cb, rb)) = items[a], items[b]
            g = math.dist(ca, cb) - ra - rb
            if g < 2:
                errs.append(f"{na} と {nb} が近い（{g:.1f}mm）")
    # 3. 下からねじを入れる穴・線の穴が、フランジ（板のすぐ下の鋼の板）にかからないか
    flanges = [F[f"flange{i}"] for i in P.WHEEL_DEG]
    for name, (c, r) in holes.items():
        if name.startswith("輪"):
            continue
        need = r + (1.0 if name.startswith("線") else 3.0)  # 線の穴は穴の縁から、ねじは頭（半径 3）から
        d = min(face(circ(c, 0.01)).distance_to(fl) for fl in flanges)
        if d < need:
            errs.append(f"{name} がフランジに近い（中心から {d:.1f}mm、{need:.1f}mm 以上要る）")
    # 4. 柱と線の穴が基板にかからないか（柱は金属の柱の半径 3.2 ＋ 1）
    board = F["board"]
    for name, (c, r) in holes.items():
        if name.startswith("柱") or name.startswith("線"):
            need = (3.2 if name.startswith("柱") else r) + 1.0
            d = face(circ(c, 0.01)).distance_to(board)
            if d < need:
                errs.append(f"{name} が基板に近い（{d:.1f}mm）")
    # 5. モータどうし、モータと電池の受け
    for a, b in ((0, 1), (1, 2), (2, 0)):
        d = F[f"motor{a}"].distance_to(F[f"motor{b}"])
        notes.append(f"モータ{a} と モータ{b} の胴のすきま（上から見て）: {d:.1f}mm")
        if d < 10:
            errs.append(f"モータ{a} と モータ{b} が近い")
    for i in P.WHEEL_DEG:
        d = F[f"motor{i}"].distance_to(F["tray"])
        if d < 3:
            errs.append(f"モータ{i} と電池の受けが近い（{d:.1f}mm）")
    notes.append("モータと電池の受け: " + "、".join(f"モータ{i} {F[f'motor{i}'].distance_to(F['tray']):.1f}mm" for i in P.WHEEL_DEG))
    # 6. 数字
    rear = R0 - P.MOTOR_BACK_MAX
    notes.append(f"R {P.R}mm: 内側の列 {R0}mm、外側の列 {R0 + P.HOLE_AX}mm、モータの後ろの端 {rear}〜{R0 - P.MOTOR_BACK}mm、"
                 f"ホイールの接地点どうしの距離 {P.R * math.sqrt(3):.1f}mm")
    far = max(math.hypot(*h) for i in P.WHEEL_DEG for h in bracket_holes(i))
    notes.append(f"ブラケットの穴の、板の縁からの最小: {min(edge_dist(*h) for i in P.WHEEL_DEG for h in bracket_holes(i)):.1f}mm（中心から最も遠い穴 {far:.1f}mm）")
    return errs, notes


# --- 図 ---------------------------------------------------------------------------
def layout_svg(path):
    S = shapes()
    sc, W, H = 2.4, 760, 860
    cx, cy = 380, 430
    X = lambda x: cx + x * sc
    Y = lambda y: cy - y * sc
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
           f'<rect width="{W}" height="{H}" fill="#fff"/>']
    font = "font-family=\"'Yu Gothic','Meiryo',sans-serif\""
    txt = lambda x, y, s, size=11, extra="": out.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" {font} {extra}>{s}</text>')
    path_of = lambda poly: "M" + "L".join(f"{X(x):.1f},{Y(y):.1f}" for x, y in poly) + "Z"
    sty = {
        "wheel": 'fill="#4a4a4a" fill-opacity="0.85" stroke="#222"',
        "motor": 'fill="#9a9a9a" fill-opacity="0.3" stroke="#555" stroke-dasharray="4 3"',
        "flange": 'fill="#8fa3c0" fill-opacity="0.45" stroke="#3a4b65" stroke-dasharray="4 3"',
        "tray": 'fill="#d97a6a" fill-opacity="0.3" stroke="#8a3a2a" stroke-dasharray="4 3"',
        "board": 'fill="#3d9a6a" fill-opacity="0.18" stroke="#1d5a3a" stroke-width="1.5"',
        "sw1": 'fill="#e03030" fill-opacity="0.7" stroke="#801010"',
    }
    txt(20, 30, "中央板の配置（上から見た図）", 18, 'font-weight="bold"')
    txt(20, 50, "黄色の四角が中央板（170mm）。破線は板の下にある物。数字は cad/params.py の値（測った値と仮の値）。", 11, 'fill="#444"')
    for k in ("motor", "flange", "tray", "wheel"):
        for name, poly in S.items():
            if name.startswith(k) and len(poly) > 2:
                out.append(f'<path d="{path_of(poly)}" {sty[k]}/>')
    h, r = HALF, P.PLATE_CORNER_R
    out.append(f'<rect x="{X(-h):.1f}" y="{Y(h):.1f}" width="{2 * h * sc:.1f}" height="{2 * h * sc:.1f}" rx="{r * sc:.1f}" fill="#f4c46a" fill-opacity="0.45" stroke="#8a6410" stroke-width="1.5"/>')
    out.append(f'<path d="{path_of(S["board"])}" {sty["board"]}/>')
    out.append(f'<path d="{path_of(S["sw1"])}" {sty["sw1"]}/>')
    for i in P.WHEEL_DEG:
        for hx, hy in bracket_holes(i):
            out.append(f'<circle cx="{X(hx):.1f}" cy="{Y(hy):.1f}" r="{1.7 * sc:.1f}" fill="#fff" stroke="#222"/>')
    for x, y in P.WIRE_HOLES:
        out.append(f'<circle cx="{X(x):.1f}" cy="{Y(y):.1f}" r="{P.WIRE_HOLE_D / 2 * sc:.1f}" fill="#fff" stroke="#8a6410"/>')
    for x, y in P.POSTS:
        out.append(f'<circle cx="{X(x):.1f}" cy="{Y(y):.1f}" r="{3.2 * sc:.1f}" fill="#777" stroke="#222"/>')
    for x, y in P.TRAY_BOLTS:
        out.append(f'<circle cx="{X(x):.1f}" cy="{Y(y):.1f}" r="{1.7 * sc:.1f}" fill="#fff" stroke="#8a3a2a"/>')
    for i, d in P.WHEEL_DEG.items():
        x, y = at(d, P.R + 24)
        txt(X(x), Y(y) + 5, f"輪{i}", 14, 'text-anchor="middle" font-weight="bold"')
    lab = lambda x, y, s, color="#222", size=11: txt(X(x), Y(y), s, size, f'text-anchor="middle" fill="{color}"')
    lab(0, 10, "基板 150 × 90（部品面が上）", "#1d5a3a", 12)
    lab(33, 62, "USB ↑", "#1d5a3a")
    lab(-11, -68, "J9 ↓", "#1d5a3a")
    lab(-54, 26, "モータの線", "#8a6410", 10)
    lab(54, 26, "エンコーダの線", "#8a6410", 10)
    lab(0, -100, "電池（板の下）", "#8a3a2a", 10)
    x, y = at(P.SW1_DEG, P.SW1_R + 30)
    lab(x, y, "SW1", "#801010")
    lab(75, 63, "柱", "#444", 10)
    out.append(f'<line x1="40" y1="{H - 40}" x2="{40 + 50 * sc}" y2="{H - 40}" stroke="#222" stroke-width="2"/>')
    txt(40, H - 46, "50mm", 10)
    legend = [("wheel", "ホイール"), ("flange", "フランジ（板の下）"), ("motor", "モータ（板の下）"), ("tray", "電池の受け（板の下）"), ("board", "基板（板の上）"), ("sw1", "SW1")]
    for k, (c, s) in enumerate(legend):
        lx, ly = 380 + (k % 2) * 180, H - 70 + (k // 2) * 20
        out.append(f'<rect x="{lx}" y="{ly - 10}" width="16" height="12" {sty[c]}/>')
        txt(lx + 22, ly, s, 10)
    out.append("</svg>")
    path.write_text("\n".join(out), encoding="utf-8")


def projection_svg(part, path):
    vis, hid = part.project_to_viewport((0, 0, 300), viewport_up=(0, 1, 0))
    size = max(*Compound(children=vis + hid).bounding_box().size)
    svg = ExportSVG(scale=170 / size, margin=5)
    svg.add_layer("v", line_weight=0.25)
    svg.add_shape(vis, layer="v")
    svg.write(str(path))


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    errs, notes = check()
    (HERE / "stl").mkdir(exist_ok=True)
    (HERE / "fig").mkdir(exist_ok=True)
    layout_svg(HERE / "fig" / "center-layout.svg")
    tpl = center_plate(P.TEMPLATE_T, template=True)
    bb = tpl.bounding_box()
    export_stl(tpl, str(HERE / "stl" / "center-template.stl"), tolerance=0.03, angular_tolerance=0.5)
    projection_svg(tpl, HERE / "fig" / "center-template.svg")
    notes.append(f"型紙: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f}mm → stl/center-template.stl")
    # 中央板。基板の取付穴は、基板に合わせてドリルであける
    plate = center_plate(P.PLATE_T, template=False)
    bb = plate.bounding_box()
    export_stl(plate, str(HERE / "stl" / "center-plate.stl"), tolerance=0.03, angular_tolerance=0.5)
    projection_svg(plate, HERE / "fig" / "center-plate.svg")
    clamp = P.PLATE_T - P.CBORE_DEPTH
    notes.append(f"中央板: {bb.size.X:.1f} × {bb.size.Y:.1f} × {bb.size.Z:.1f}mm、体積 {plate.volume / 1000:.0f}cm³ → stl/center-plate.stl"
                 f"（ブラケットのねじの頭を {P.CBORE_DEPTH}mm 沈め、頭の下 {clamp}mm）")
    print("\n".join("・" + n for n in notes))
    if errs:
        print(f"誤り {len(errs)} 件:")
        print("\n".join("  ✗ " + e for e in errs))
        sys.exit(1)
    print("誤り 0 件")


if __name__ == "__main__":
    main()
