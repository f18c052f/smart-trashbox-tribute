"""ゴミ箱の板（四隅の止めと一体）、止めの試し、柱。

    uv run python bin_plate.py   → stl/bin-stop-gauge.stl、stl/post.stl、stl/bin-plate.stl と fig/ の図を書き出し、検査する

ゴミ箱は「ゴミ箱の板」に載せるだけで、四隅の止めが横にずれないようにする（ねじで留めない。捨てるときは持ち上げる）。
ゴミ箱の板は、中央板の四隅に立てた柱 4 本で支える。

  - 止めの試し: ゴミ箱の板の対角の帯 2 本と、四隅の止めだけ（厚さ 3mm）。実物のゴミ箱を入れて、
    止めの位置と傾き（ゴミ箱の底の径とテーパー）を確かめる。1 隅だけでは向かい合う止めの間の距離が分からないので、四隅を刷る。
    帯の間に、すきまゲージ（厚さの違う薄い板 8 枚。数字入り）を並べて一緒に刷る。止めとゴミ箱の間に差し込んで、すきまを読む。
  - 柱: 寝かせて刷る（層が柱の長さの向きに重なり、横から押されても層の間で折れにくい）。両端の近くに、横からナットを入れる穴。
  - ゴミ箱の板: 170mm の四角、厚さ 5mm。四隅に止めと、柱のねじの穴（頭を 1mm 沈める）。
"""

import math
import sys
from pathlib import Path

from build123d import (
    Align, Axis, Box, BuildLine, BuildPart, BuildSketch, Compound, CounterBoreHole, Cylinder, ExportSVG,
    LineType, Location, Locations, Mode, Plane, Polyline, Rectangle, RectangleRounded, Rot, Text, insert,
    chamfer, export_stl, extrude, make_face, revolve,
)

import params as P

HERE = Path(__file__).parent
FONT = "Meiryo"
TAN = math.tan(math.radians(P.BIN_TAPER_DEG))
HALF = P.PLATE_SIZE / 2
STOP_R_IN0 = P.BIN_BOTTOM_R + P.STOP_GAP  # 止めの内側の面の、板の上の面での半径
STOP_R_BASE = P.BIN_FLAT_R + 2.0  # 止めの下書きの内側（ここから内は、板の上の面より上を回転体で削る）


# --- 形 ---------------------------------------------------------------------------
def bin_r(z):
    """ゴミ箱の外の半径（板の上の面から z の高さ）。参考値の底の径とテーパーから。"""
    return P.BIN_BOTTOM_R + z * TAN


def stop_sector(deg, r0, r1, n=24):
    """止めを上から見た形（中心から r0〜r1、向き deg ± STOP_HALF_DEG の扇形の帯）を点の列で。検査に使う。"""
    a0, a1 = math.radians(deg - P.STOP_HALF_DEG), math.radians(deg + P.STOP_HALF_DEG)
    outer = [(r1 * math.cos(a0 + (a1 - a0) * k / n), r1 * math.sin(a0 + (a1 - a0) * k / n)) for k in range(n + 1)]
    inner = [(r0 * math.cos(a1 - (a1 - a0) * k / n), r0 * math.sin(a1 - (a1 - a0) * k / n)) for k in range(n + 1)]
    return outer + inner


def stop_cutter(z0, h):
    """止めの内側を削る回転体: ゴミ箱の壁 ＋ すきま、上の端は面取り。z0 = ゴミ箱の底が載る面、h = 止めの高さ。"""
    zl = h - P.STOP_LEAD
    rl = STOP_R_IN0 + zl * TAN
    pts = [(0, z0), (STOP_R_IN0, z0), (rl, z0 + zl), (rl + P.STOP_LEAD + 1, z0 + h + 1), (0, z0 + h + 1)]
    with BuildPart() as c:
        with BuildSketch(Plane.XZ):
            with BuildLine():
                Polyline(*pts, close=True)
            make_face()
        revolve(axis=Axis.Z)
    return c.part


def stop_ring(z_from, z_top):
    """止め 1 個ぶんの扇形の帯（中心から STOP_R_BASE〜STOP_R_OUT、0° から 2 × STOP_HALF_DEG まで）。内側は後で削る。"""
    with BuildPart() as r:
        with BuildSketch(Plane.XZ):
            with Locations(((STOP_R_BASE + P.STOP_R_OUT) / 2, (z_from + z_top) / 2)):
                Rectangle(P.STOP_R_OUT - STOP_R_BASE, z_top - z_from)
        revolve(axis=Axis.Z, revolution_arc=2 * P.STOP_HALF_DEG)
    return r.part


def add_stops(z0, z_from, cutter, ring):
    """四隅の止めを足し、内側を削る（BuildPart の中で呼ぶ。cutter・ring は外で作っておく）。"""
    for d in P.STOP_DEG:
        insert(Rot(0, 0, d - P.STOP_HALF_DEG) * ring)
    insert(cutter, mode=Mode.SUBTRACT)


def bin_plate():
    t = P.BIN_PLATE_T
    cutter, ring = stop_cutter(t, P.STOP_H), stop_ring(t, t + P.STOP_H)
    with BuildPart() as p:
        with BuildSketch():
            RectangleRounded(P.PLATE_SIZE, P.PLATE_SIZE, P.PLATE_CORNER_R)
        extrude(amount=t)
        add_stops(t, t, cutter, ring)
        with Locations(*[(x, y, t) for x, y in P.POSTS]):
            CounterBoreHole(radius=P.M3_CLEAR / 2, counter_bore_radius=P.HEAD_D / 2, counter_bore_depth=P.BIN_PLATE_CBORE, depth=t)
    return p.part


def stop_gauge():
    t = P.GAUGE_T
    reach = P.STOP_R_OUT - 2  # 帯の端は止めの中で終える
    # 止めの高さは GAUGE_STOP_H（刷り上がりの板より低い）。位置と傾きは同じ
    cutter, ring = stop_cutter(t, P.GAUGE_STOP_H), stop_ring(0.0, t + P.GAUGE_STOP_H)
    with BuildPart() as p:
        for a in (45, -45):
            with BuildSketch():
                with Locations(Rot(0, 0, a)):
                    Rectangle(2 * reach, P.GAUGE_W)
            extrude(amount=t)
        # 止めは床（刷る台）から立てる（帯より広いので、帯の上に載せると宙に浮く）
        add_stops(t, 0.0, cutter, ring)
    return Compound(children=[p.part, *feelers()])


def feeler_y(side):
    """すきまゲージの板の、幅の中心の横の位置（2 枚並べるうちの side = ±1 の側）。"""
    return side * (P.FEELER_SIDE_GAP / 2 + P.FEELER_W / 2)


def feelers():
    """すきまゲージ: 厚さ FEELERS の板を、帯の間（0°・90°・180°・270° の向き）に 2 枚ずつ寝かせて並べる。
    外の端 FEELER_LABEL の所に、厚さの数字を浮き出しにする（ここは差し込まない）。"""
    slots = [(a, s) for a in (0, 90, 180, 270) for s in (1, -1)]
    out = []
    for (a, s), th in zip(slots, P.FEELERS):
        y = feeler_y(s)
        with BuildPart() as f:
            with BuildSketch():
                with Locations(((P.FEELER_R0 + P.FEELER_R1) / 2, y)):
                    Rectangle(P.FEELER_R1 - P.FEELER_R0, P.FEELER_W)
            extrude(amount=th)
            with BuildSketch(Plane.XY.offset(th)) as sk:
                with Locations((P.FEELER_R1 - P.FEELER_LABEL / 2, y)):
                    Text(f"{th:.1f}", P.FEELER_TEXT, font=FONT, align=(Align.CENTER, Align.CENTER))
            extrude(sk.sketch, amount=P.FEELER_TEXT_H)
        out.append(f.part.rotate(Axis.Z, a))
    return out


def nut_corner():
    return P.NUT_POCKET_AF / math.cos(math.radians(30))


def post():
    """柱を、刷る向き（寝かせて、長さを X に）で作る。ナットの穴は上（刷るときの上の面）に開く。"""
    L, W = P.POST_L, P.POST_W
    with BuildPart() as p:
        Box(L, W, W)
        chamfer(p.edges().filter_by(Axis.X), P.POST_CHAMFER)
        with Locations(Location((0, 0, 0), (0, 90, 0))):
            Cylinder(P.POST_HOLE / 2, L + 2, mode=Mode.SUBTRACT)
        bottom = -nut_corner() / 2  # 穴の底（軸から）。ナットが角を下にして座ると、中心がほぼ軸に来る
        for x in (-L / 2 + P.POST_END, L / 2 - P.POST_END - P.NUT_SLOT_L):
            with Locations((x + P.NUT_SLOT_L / 2, 0, (bottom + W / 2 + 1) / 2)):
                Box(P.NUT_SLOT_L, P.NUT_POCKET_AF, W / 2 + 1 - bottom, mode=Mode.SUBTRACT)
    return p.part.moved(Location((L / 2, 0, W / 2)))


# --- 検査 -------------------------------------------------------------------------
def edge_dist(x, y):
    a, b, c = abs(x), abs(y), HALF - P.PLATE_CORNER_R
    if a > c and b > c:
        return P.PLATE_CORNER_R - math.hypot(a - c, b - c)
    return min(HALF - a, HALF - b)


def check(parts):
    errs, notes = [], []
    # 1. 造形範囲（170mm 以内）
    for name, part in parts.items():
        s = part.bounding_box().size
        notes.append(f"{name}: {s.X:.1f} × {s.Y:.1f} × {s.Z:.1f}mm、体積 {part.volume / 1000:.1f}cm³")
        if max(s.X, s.Y) > P.PLATE_SIZE + 0.01:
            errs.append(f"{name} が 170mm を超える")
    # 2. 止めが板の縁から離れているか、柱のねじの頭と離れているか
    pts = [q for d in P.STOP_DEG for q in stop_sector(d, STOP_R_BASE, P.STOP_R_OUT)]
    m = min(edge_dist(*q) for q in pts)
    notes.append(f"止めの外の端 → 板の縁: {m:.1f}mm")
    if m < 2.0:
        errs.append("止めが板の縁に近い")
    head_gap = math.hypot(*P.POSTS[0]) - P.HEAD_D / 2 - P.STOP_R_OUT
    notes.append(f"止めの外の面 → 柱のねじの頭を沈める穴: {head_gap:.1f}mm")
    if head_gap < 3.0:
        errs.append("止めが柱のねじの頭に近い（ドライバが入らない）")
    for x, y in P.POSTS:
        if edge_dist(x, y) - P.HEAD_D / 2 < 2.0:
            errs.append("柱のねじの穴が板の縁に近い")
    # 3. ゴミ箱とのすきま（参考値で）。止めの上の面の幅
    zl = P.STOP_H - P.STOP_LEAD
    gap0 = STOP_R_IN0 - bin_r(0)
    gapl = STOP_R_IN0 + zl * TAN - bin_r(zl)
    top_land = P.STOP_R_OUT - (STOP_R_IN0 + zl * TAN + P.STOP_LEAD)
    notes.append(f"止めとゴミ箱のすきま（Ø{2 * P.BIN_BOTTOM_R:.1f}・{P.BIN_TAPER_DEG}°で）: 下 {gap0:.2f}mm、面取りの下 {gapl:.2f}mm。"
                 f"止めの内側の面は 板の上で中心から {STOP_R_IN0:.1f}mm（向かい合う止めの間 {2 * STOP_R_IN0:.1f}mm）")
    notes.append(f"止めの厚さ: 下 {P.STOP_R_OUT - STOP_R_IN0:.1f}mm、上の平らな所 {top_land:.1f}mm")
    if top_land < 2.0:
        errs.append("止めの上が細すぎる")
    if P.BIN_FLAT_R > HALF:
        errs.append("ゴミ箱の平らな底が板からはみ出す")
    # 3b. すきまゲージ: 止めの上から帯まで届くか、帯・止めから離れているか、見込みのすきまを読めるか
    reach = P.FEELER_R1 - P.FEELER_R0 - P.FEELER_LABEL
    edge = max(abs(feeler_y(1)), abs(feeler_y(-1))) + P.FEELER_W / 2  # 板の外の縁の横の位置
    to_strip = (P.FEELER_R0 - edge) / math.sqrt(2) - P.GAUGE_W / 2  # 内の角 → 45° の帯の縁
    corner_deg = math.degrees(math.atan2(edge, P.FEELER_R1))  # 外の角の向き（止めは 45° ± STOP_HALF_DEG）
    lo, hi = (2 * STOP_R_IN0 - d for d in reversed(P.BIN_BOTTOM_D_EST))
    notes.append(f"すきまゲージ: 差し込める長さ {reach:.0f}mm（試しの止め {P.GAUGE_STOP_H:.0f}mm）、帯まで {to_strip:.1f}mm、"
                 f"外の角の向き {corner_deg:.1f}°（止めは {45 - P.STOP_HALF_DEG:.0f}° から）。"
                 f"見込みのすきま（押し付けて反対側。底 Ø{P.BIN_BOTTOM_D_EST[0]:.1f}〜{P.BIN_BOTTOM_D_EST[1]:.1f}）{lo:.1f}〜{hi:.1f}mm、"
                 f"ゲージ {min(P.FEELERS)}〜{max(P.FEELERS)}mm")
    if reach < P.GAUGE_STOP_H + 2:
        errs.append("すきまゲージが短く、止めの下まで届かない")
    if to_strip < 2.0:
        errs.append("すきまゲージが帯に近い（刷ると付く）")
    if corner_deg > 45 - P.STOP_HALF_DEG - 10:
        errs.append("すきまゲージが止めに近い")
    if lo < min(P.FEELERS) or hi > max(P.FEELERS):
        errs.append("見込みのすきまが、すきまゲージの厚さの幅に入らない")
    # 4. ねじの長さ（手元: 8・10・12mm）
    nut = P.NUT_T
    bottom = P.PLATE_T + P.POST_END + nut
    top = P.BIN_PLATE_T - P.BIN_PLATE_CBORE + P.POST_END + nut
    for where, need, L in (("柱の下（中央板 6mm を通す）", bottom, 12), ("柱の上（ゴミ箱の板）", top, 10)):
        over = L - need
        notes.append(f"{where}: M3 × {L}、ナットの先へ {over:.1f}mm 出る")
        if over < 0.5:
            errs.append(f"{where} の M3 × {L} がナットを通り抜けない")
    # 5. 柱の肉: ナットの穴の横の壁、端の壁
    side = (P.POST_W - P.NUT_POCKET_AF) / 2
    notes.append(f"柱: ナットの穴の横の壁 {side:.1f}mm、端の壁 {P.POST_END}mm")
    if side < 2.5:
        errs.append("柱のナットの穴の横の壁が薄い")
    # 6. 高さ: 基板の部品とゴミ箱の板の下
    z_bp = P.CP_TOP + P.POST_L
    z_board = P.CP_TOP + P.BOARD_SPACER + P.BOARD_T
    gap_c1 = z_bp - (z_board + P.TALLEST)
    gap_drv = z_bp - (z_board + P.DRIVER_H)
    notes.append(f"高さ（床から）: 中央板の上 {P.CP_TOP:.0f}、基板の上の面 {z_board:.1f}、ゴミ箱の板 {z_bp:.0f}〜{z_bp + P.BIN_PLATE_T:.0f}、"
                 f"ゴミ箱の上の縁 {z_bp + P.BIN_PLATE_T + P.BIN_H:.0f}")
    notes.append(f"ゴミ箱の板の下 → C1 の上 {gap_c1:.1f}mm、ドライバの上 {gap_drv:.1f}mm（10mm 以上）")
    if gap_drv < 10 or gap_c1 < 3:
        errs.append("ゴミ箱の板が基板の部品に近い（柱を長くする）")
    return errs, notes


# --- 図 ---------------------------------------------------------------------------
def write_svg(part, path, origin, up, hidden=True, width=170):
    vis, hid = part.project_to_viewport(origin, viewport_up=up)
    size = max(*Compound(children=vis + hid).bounding_box().size)
    svg = ExportSVG(scale=width / size, margin=5)
    svg.add_layer("v", line_weight=0.3)
    svg.add_shape(vis, layer="v")
    if hidden:
        svg.add_layer("h", line_color="silver", line_type=LineType.ISO_DOT, line_weight=0.15)
        svg.add_shape(hid, layer="h")
    svg.write(str(path))


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    parts = {"止めの試し": stop_gauge(), "柱": post(), "ゴミ箱の板": bin_plate()}
    errs, notes = check(parts)
    (HERE / "stl").mkdir(exist_ok=True)
    (HERE / "fig").mkdir(exist_ok=True)
    files = {"止めの試し": "bin-stop-gauge", "柱": "post", "ゴミ箱の板": "bin-plate"}
    for name, part in parts.items():
        export_stl(part, str(HERE / "stl" / f"{files[name]}.stl"), tolerance=0.03, angular_tolerance=0.3)
    write_svg(parts["止めの試し"], HERE / "fig" / "bin-stop-gauge.svg", (-150, -220, 160), (0, 0, 1), hidden=False)
    write_svg(parts["ゴミ箱の板"], HERE / "fig" / "bin-plate.svg", (-150, -220, 160), (0, 0, 1), hidden=False)
    write_svg(parts["柱"], HERE / "fig" / "post.svg", (-60, -90, 70), (0, 0, 1), width=120)
    print("\n".join("・" + n for n in notes))
    print("→ " + "、".join(f"stl/{f}.stl" for f in files.values()) + "、fig/bin-stop-gauge.svg、fig/bin-plate.svg、fig/post.svg")
    if errs:
        print(f"誤り {len(errs)} 件:")
        print("\n".join("  ✗ " + e for e in errs))
        sys.exit(1)
    print("誤り 0 件")


if __name__ == "__main__":
    main()
