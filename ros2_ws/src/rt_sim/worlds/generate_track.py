#!/usr/bin/env python3
"""TEKNOFEST Robotaksi pisti SDF uretici (sartname Sekil 1 gorseline gore).
Yuksek estetik, puresuz kavisli yollar, gercekci otopark, tunel yazilari ve detayli bariyerler.

Kullanim:
  python3 generate_track.py > track.sdf                 # dunya (SDF), degismedi
  python3 generate_track.py --map <cikti_onek>           # <onek>.pgm + <onek>.yaml (statik harita)
  python3 generate_track.py --walls perimeter > track_perimeter.sdf   # ic duvarsiz varyant

Es-uretim: bu script degisirse hem `track.sdf` (rt_sim/worlds/) hem `track_static.pgm/.yaml`
(rt_bringup/maps/) YENIDEN uretilmeli (STATIK_HARITA_PLANI.md SS2 "Dunya/harita es-uretim
disiplini") - ayrisirlarsa global plan hayalete karsi cizilir:
  python3 generate_track.py > ../../rt_sim/worlds/track.sdf
  python3 generate_track.py --map ../../rt_bringup/maps/track_static
  python3 generate_track.py --walls perimeter > ../../rt_sim/worlds/track_perimeter.sdf

Olcek: 1 px ~ 0.1 m. Yollar 7 m genis (3.5 m serit).
Koordinat sistemi: arac (0,0)'da, alt yolun uzerinde, +x yonune bakar.
"""
import argparse
import math
import os
import sys

_cli = argparse.ArgumentParser(add_help=True)
_cli.add_argument("--map", metavar="CIKTI_ONEK", default=None,
                   help="SDF yerine <onek>.pgm + <onek>.yaml (statik costmap haritasi) uretir.")
_cli.add_argument("--graph", metavar="CIKTI_YAML", default=None,
                   help="SDF yerine yonlu serit-seviyesi rota grafi (GOREV_LISTESI 4.3 M1) uretir.")
_cli.add_argument("--graph-png", metavar="CIKTI_PNG", default=None,
                   help="--graph ile birlikte: graf kenarlarini statik harita rasteri uzerine "
                        "cizen debug overlay PNG'si (Pillow gerekir).")
_cli.add_argument("--walls", choices=["full", "perimeter", "none"], default="full",
                   help="full: mevcut davranis (tum bariyerler, varsayilan). "
                        "perimeter: 'ic' duvarlar (blok kenarlari + donel kavsak yaylari) atilir, "
                        "dis cevre + durak cebi girintileri + tunel kalir (gercek pist provasi). "
                        "none: tum bariyerler atilir (uc durum testi).")
_args = _cli.parse_args()
WALLS_MODE = _args.walls

# ---- Pist yerlesimi (metre) ----
RB = (17.7, 15.3)          # donel kavsak merkezi
RB_R_OUTER = 8.5           # donel kavsak dis yaricapi
RB_R_ISLAND = 4.5          # kaldırım adası yarıçapı
RB_R_GREEN = 3.0           # yesil ada yaricapi
RW = 7.0                   # yol genisligi

# (merkez_y, x_bas, x_son)
H_ROADS = [(55.8, -17.5, 64.0),
           (40.5, -17.5, 40.0),
           (15.3, -17.5, 40.0),
           (0.0,  -17.5, 40.0),
           (31.5,  40.0, 64.0)]   # otopark giris yolu (alt)
# (merkez_x, y_bas, y_son)
V_ROADS = [(-14.0, -3.5, 59.3),
           (-0.3,  -3.5, 59.3),
           (17.7,  -3.5, 59.3),
           (36.5,  -3.5, 59.3),
           (47.0,  28.0, 59.3)]   # otopark bolgesi dikey yolu

# kaldırım adaları (x0,x1,y0,y1)
BLOCK_COLS = [(-10.5, -3.8), (3.2, 14.2), (21.2, 33.0)]
BLOCK_ROWS = [(44.0, 52.3), (18.8, 37.0), (3.5, 11.8)]
EXTRA_BLOCKS = [(40.0, 43.5, 35.0, 52.3)]

# otopark bolgesi (sag ust)
APRON = (50.5, 64.0, 28.0, 59.3)       # koyu zemin x0,x1,y0,y1
PARK_X0, PARK_X1 = 57.0, 63.8          # cep derinligi
PARK_Y0, PARK_STEP, PARK_N = 31.0, 3.0, 7   # 7 cep

# tunel (sol-orta dikey yol uzerinde)
TUNNEL_XC, TUNNEL_Y0, TUNNEL_Y1 = -0.3, 21.0, 38.0
TUNNEL_WALL_T = 0.25        # duvar_sol/duvar_sag kutu kalinligi (asagidaki "Tunel" bolumuyle ayni)

# Durak cepleri (x0,x1,y0,y1) - STATIK_HARITA_PLANI.md SS2: WAIT_FOR_PASSENGER hedefleri buraya
# duser, statik haritada surulebilir isaretlenmezse durak gorevleri planlanamaz. Degerler
# asagidaki "Bariyer Duvarlar" bolumundeki durak cebi U-oyugu cizgileriyle (sol: -17.8/-20.9/
# 13.5/24.5, alt: -5.5/5.5/-3.8/-6.9, orta: 21.45/24.6/27.5/36.75) birebir eslesir.
DURAK_POCKETS = [
    (-20.9, -17.8, 13.5, 24.5),   # durak_sol
    (-5.5,   5.5, -6.9,  -3.8),   # durak_alt
    (21.45, 24.6, 27.5,  36.75),  # durak_orta (blok girintisi)
]

# (x, y, kapatılan yol tarafı): -1 güney, +1 kuzey. Tek `(35,10)` görevi trafik yönü
# nedeniyle dönel kavşaktan gelip y=15.3 yolunu kullanır; kapılar bu gerçek yaklaşım üzerindedir.
SLALOM_GATES = [(27.0, 15.3, 1), (31.0, 15.3, -1)]
SLALOM_CONE_OFFSETS = (1.5, 2.25, 3.0)

# Renk Paleti (Gercekci ve Estetik RGB)
ASPHALT = (0.15, 0.15, 0.17)
GROUND  = (0.40, 0.42, 0.44)
WHITE   = (0.90, 0.92, 0.94)
# Asfaltla benzer açıklık, adaların dinamik beyaz eşiğine şerit olarak girmesini önler.
ISLAND_SURFACE = (0.08, 0.24, 0.08)
LINE    = (1.00, 1.00, 1.00)
YELLOW  = (1.00, 0.85, 0.00)
LINE_YELLOW = (1.00, 0.80, 0.05)
BLUE    = (0.08, 0.22, 0.78)
GREEN   = (0.18, 0.78, 0.15)
ORANGE  = (1.00, 0.45, 0.05)
CONE_STRIPE = (0.04, 0.08, 0.18)
RED     = (0.88, 0.12, 0.12)
BARRIER_RED   = (0.85, 0.15, 0.15)
BARRIER_WHITE = (0.92, 0.92, 0.92)


def mat(c):
    r, g, b = c
    return (f"<material><ambient>{r} {g} {b} 1</ambient>"
            f"<diffuse>{r} {g} {b} 1</diffuse>"
            f"<specular>0.1 0.1 0.1 1</specular></material>")


def box_vis(n, x, y, z, sx, sy, sz, c, yaw=0.0):
    return (f'<visual name="{n}"><pose>{x:.3f} {y:.3f} {z:.4f} 0 0 {yaw:.4f}</pose>'
            f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.4f}</size></box></geometry>'
            f'{mat(c)}</visual>')


def box_col(n, x, y, z, sx, sy, sz, yaw=0.0):
    return (f'<collision name="{n}"><pose>{x:.3f} {y:.3f} {z:.4f} 0 0 {yaw:.4f}</pose>'
            f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.4f}</size></box></geometry></collision>')


def cyl_vis(n, x, y, z, r, l, c):
    return (f'<visual name="{n}"><pose>{x:.3f} {y:.3f} {z:.4f} 0 0 0</pose>'
            f'<geometry><cylinder><radius>{r:.3f}</radius><length>{l:.4f}</length></cylinder></geometry>'
            f'{mat(c)}</visual>')


def cyl_col(n, x, y, z, r, l):
    return (f'<collision name="{n}"><pose>{x:.3f} {y:.3f} {z:.4f} 0 0 0</pose>'
            f'<geometry><cylinder><radius>{r:.3f}</radius><length>{l:.4f}</length></cylinder></geometry></collision>')


def static_model(name, parts, x=0, y=0, z=0, yaw=0.0):
    body = "\n        ".join(parts)
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {z} 0 0 {yaw}</pose>
      <link name="link">
        {body}
      </link>
    </model>"""


def draw_rounded_box(prefix, x0, x1, y0, y1, z, sz, r, c, col=True):
    """Kavislendirilmis koselere sahip 3D ada/blok olusturur."""
    parts = []
    w = x1 - x0
    h = y1 - y0
    if r <= 0 or 2 * r > w or 2 * r > h:
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        parts.append(box_vis(f"{prefix}_center", cx, cy, z, w, h, sz, c))
        if col:
            parts.append(box_col(f"{prefix}_center_c", cx, cy, z, w, h, sz))
        return parts

    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    inner_w = w - 2 * r
    inner_h = h - 2 * r

    if inner_w > 0.01 and inner_h > 0.01:
        parts.append(box_vis(f"{prefix}_c", cx, cy, z, inner_w, inner_h, sz, c))
        if col:
            parts.append(box_col(f"{prefix}_c_col", cx, cy, z, inner_w, inner_h, sz))

    if inner_h > 0.01:
        parts.append(box_vis(f"{prefix}_l", x0 + r / 2, cy, z, r, inner_h, sz, c))
        parts.append(box_vis(f"{prefix}_r", x1 - r / 2, cy, z, r, inner_h, sz, c))
        if col:
            parts.append(box_col(f"{prefix}_l_col", x0 + r / 2, cy, z, r, inner_h, sz))
            parts.append(box_col(f"{prefix}_r_col", x1 - r / 2, cy, z, r, inner_h, sz))

    if inner_w > 0.01:
        parts.append(box_vis(f"{prefix}_b", cx, y0 + r / 2, z, inner_w, r, sz, c))
        parts.append(box_vis(f"{prefix}_t", cx, y1 - r / 2, z, inner_w, r, sz, c))
        if col:
            parts.append(box_col(f"{prefix}_b_col", cx, y0 + r / 2, z, inner_w, r, sz))
            parts.append(box_col(f"{prefix}_t_col", cx, y1 - r / 2, z, inner_w, r, sz))

    corners = [(x0 + r, y0 + r), (x1 - r, y0 + r),
               (x0 + r, y1 - r), (x1 - r, y1 - r)]
    for idx, (px, py) in enumerate(corners):
        parts.append(cyl_vis(f"{prefix}_cor_{idx}", px, py, z, r, sz, c))
        if col:
            parts.append(cyl_col(f"{prefix}_cor_{idx}_col", px, py, z, r, sz))

    return parts


models = []

# ---- Asfalt Yollar ve Apron ----
parts = []
for i, (y, x0, x1) in enumerate(H_ROADS):
    parts.append(box_vis(f"h{i}", (x0 + x1) / 2, y, 0.008, x1 - x0, RW, 0.002, ASPHALT))
for i, (x, y0, y1) in enumerate(V_ROADS):
    parts.append(box_vis(f"v{i}", x, (y0 + y1) / 2, 0.008, RW, y1 - y0, 0.002, ASPHALT))

ax0, ax1, ay0, ay1 = APRON
parts.append(box_vis("apron", (ax0 + ax1) / 2, (ay0 + ay1) / 2, 0.008,
                     ax1 - ax0, ay1 - ay0, 0.002, ASPHALT))

# Donel kavsak yollari ve adalari (katmanli z yuksekliği ile kusursuz birlesim)
parts.append(cyl_vis("rb_road", RB[0], RB[1], 0.010, RB_R_OUTER, 0.002, ASPHALT))
parts.append(cyl_vis("rb_island", RB[0], RB[1], 0.012, RB_R_ISLAND, 0.002,
                     ISLAND_SURFACE))
models.append(static_model("asfalt", parts))


# ---- Kaldırım Adaları (Kavisli Köşeler) ----
parts = []
i = 0
for (x0, x1) in BLOCK_COLS:
    for (y0, y1) in BLOCK_ROWS:
        parts.extend(draw_rounded_box(f"b{i}", x0, x1, y0, y1, 0.004, 0.002, 2.0,
                                      ISLAND_SURFACE, col=False))
        i += 1
for (x0, x1, y0, y1) in EXTRA_BLOCKS:
    parts.extend(draw_rounded_box(f"b{i}", x0, x1, y0, y1, 0.004, 0.002, 1.8,
                                  ISLAND_SURFACE, col=False))
    i += 1
models.append(static_model("bloklar", parts))


# ---- Serit Cizgileri ve Yaya Gecitleri ----
def near(v, vals, tol):
    return any(abs(v - w) < tol for w in vals)

parts = []
i = 0
vxs = [v[0] for v in V_ROADS]
hys = [h[0] for h in H_ROADS]

# Kesikli cizgiler: kavsaklar arasi her serbest bolume esit aralikla,
# ortalanmis sekilde doselenir (rastgele hizalanma olmaz).
def free_spans(a0, a1, blocks):
    segs = [(a0, a1)]
    for g0, g1 in blocks:
        ns = []
        for s0, s1 in segs:
            if g1 <= s0 or g0 >= s1:
                ns.append((s0, s1)); continue
            if g0 > s0 + 0.5:
                ns.append((s0, g0))
            if g1 < s1 - 0.5:
                ns.append((g1, s1))
        segs = ns
    return segs

PITCH, DASH = 3.0, 1.2
EDGE_INSET, EDGE_W = 0.25, 0.15   # kenar cizgisi: yol kenarindan iceri kaciklik / cizgi genisligi

def add_edges(parts, tag, fixed, a0, a1, horiz, blocks, blocks_neg=(), blocks_pos=()):
    k = 0
    for side, extra in ((-1.0, blocks_neg), (1.0, blocks_pos)):
        off = fixed + side * (RW / 2 - EDGE_INSET)
        for s0, s1 in free_spans(a0 + 0.8, a1 - 0.8, list(extra)):
            if s1 - s0 < 0.6:
                continue
            c = (s0 + s1) / 2
            if horiz:
                parts.append(box_vis(f"{tag}{k}", c, off, 0.015, s1 - s0, EDGE_W, 0.002, LINE))
            else:
                parts.append(box_vis(f"{tag}{k}", off, c, 0.015, EDGE_W, s1 - s0, 0.002, LINE))
            k += 1

def add_dashes(parts, tag, fixed, a0, a1, horiz, blocks):
    k = 0
    for s0, s1 in free_spans(a0 + 0.8, a1 - 0.8, blocks):
        L = s1 - s0
        n = int((L + (PITCH - DASH)) // PITCH)
        if n < 1:
            continue
        start = s0 + (L - (n * PITCH - (PITCH - DASH))) / 2
        for j in range(n):
            c = start + j * PITCH + DASH / 2
            if horiz:
                parts.append(box_vis(f"{tag}{k}", c, fixed, 0.015,
                                     DASH, 0.15, 0.002, LINE))
            else:
                parts.append(box_vis(f"{tag}{k}", fixed, c, 0.015,
                                     0.15, DASH, 0.002, LINE))
            k += 1

# Kavsak "cizgisiz" alan yarim-genisligi: kesisen yolun yarim-genisligi (RW/2=3.5) + kucuk bir
# dur-cizgisi payi (0.75m) - cizgiler kavsagin hemen disinda baslar/biter. Onceki sabit (5.5,
# yani 2.0m pay) donus manevrasinin ONCESINDE VE SIRASINDA ~11m boyunca hicbir serit
# gorulmemesine yol aciyordu (lane_detector_node bu aralikta valid=False dondurur,
# LaneKeepingCritic devre disi kalir) - 2026-07-14 canli testte aracin J_v2_h1 kavsaginin
# hemen otesinde (donus manevrasindan HEMEN sonra) sikismasiyla iliskilendirildi (bkz.
# DURUM_RAPORU). JUNCTION_ARC_R, kose yuvarlama yayinin kenar-cizgisi kaçikligina (EDGE_INSET
# ile add_edges'teki ayni hesap) gore turetilir - JUNCTION_CLEAR_HALF degisince tutarli kalir.
JUNCTION_CLEAR_HALF = RW / 2 + 0.75
JUNCTION_ARC_R = JUNCTION_CLEAR_HALF - (RW / 2 - EDGE_INSET)

for ri, (y, x0, x1) in enumerate(H_ROADS):
    blocks = []
    blocks_neg = []
    blocks_pos = []
    for (vx, vy0, vy1) in V_ROADS:
        if x0 - 1 <= vx <= x1 + 1 and vy0 - 3.6 <= y <= vy1 + 3.6:
            blocks.append((vx - JUNCTION_CLEAR_HALF, vx + JUNCTION_CLEAR_HALF))
            if vy0 < y - 3.6: blocks_neg.append((vx - JUNCTION_CLEAR_HALF, vx + JUNCTION_CLEAR_HALF))
            if vy1 > y + 3.6: blocks_pos.append((vx - JUNCTION_CLEAR_HALF, vx + JUNCTION_CLEAR_HALF))
    if abs(y - RB[1]) < RB_R_OUTER + 2.0:
        b = (RB[0] - RB_R_OUTER - 2.5, RB[0] + RB_R_OUTER + 2.5)
        blocks.append(b); blocks_neg.append(b); blocks_pos.append(b)
    if abs(y) < 0.1:
        blocks.append((-9.3, -4.7))          # alt yaya gecidi
    if ri == 4:
        b = (50.0, 65.0)
        blocks.append(b); blocks_neg.append(b); blocks_pos.append(b)
    add_dashes(parts, f"dh{ri}_", y, x0, x1, True, blocks)
    if abs(y) < 0.1: blocks_neg.append((-6.0, 6.0))
    add_edges(parts, f"eh{ri}_", y, x0, x1, True, blocks, blocks_neg=blocks_neg, blocks_pos=blocks_pos)

for ri, (x, y0, y1) in enumerate(V_ROADS):
    blocks = []
    blocks_neg = []
    blocks_pos = []
    for (hy, hx0, hx1) in H_ROADS:
        if y0 - 1 <= hy <= y1 + 1 and hx0 - 3.6 <= x <= hx1 + 3.6:
            blocks.append((hy - JUNCTION_CLEAR_HALF, hy + JUNCTION_CLEAR_HALF))
            if hx0 < x - 3.6: blocks_neg.append((hy - JUNCTION_CLEAR_HALF, hy + JUNCTION_CLEAR_HALF))
            if hx1 > x + 3.6: blocks_pos.append((hy - JUNCTION_CLEAR_HALF, hy + JUNCTION_CLEAR_HALF))
    if abs(x - RB[0]) < RB_R_OUTER + 2.0:
        b = (RB[1] - RB_R_OUTER - 2.5, RB[1] + RB_R_OUTER + 2.5)
        blocks.append(b); blocks_neg.append(b); blocks_pos.append(b)
    if abs(x + 14.0) < 0.1:
        blocks.append((47.4, 51.2))          # sol yaya gecidi
    add_dashes(parts, f"dv{ri}_", x, y0, y1, False, blocks)
    if abs(x + 14.0) < 0.1: blocks_neg.append((13.0, 25.0))
    if abs(x - 17.7) < 0.1: blocks_pos.append((27.0, 37.25))
    add_edges(parts, f"ev{ri}_", x, y0, y1, False, blocks, blocks_neg=blocks_neg, blocks_pos=blocks_pos)

# Add connecting arcs at intersections
EDGE_ARC_STEP = 5
arc_idx = 0
for (hy, hx0, hx1) in H_ROADS:
    for (vx, vy0, vy1) in V_ROADS:
        if hx0 - 1 <= vx <= hx1 + 1 and vy0 - 1 <= hy <= vy1 + 1:
            has_W = hx0 < vx - 3.6
            has_E = hx1 > vx + 3.6
            has_S = vy0 < hy - 3.6
            has_N = vy1 > hy + 3.6

            def draw_arc(cx, cy, r_arc, start_deg, end_deg):
                global arc_idx
                n_steps = abs(end_deg - start_deg) // EDGE_ARC_STEP
                step = EDGE_ARC_STEP if end_deg > start_deg else -EDGE_ARC_STEP
                for j in range(n_steps):
                    a = math.radians(start_deg + (j + 0.5) * step)
                    seg = r_arc * math.radians(EDGE_ARC_STEP) * 1.08
                    parts.append(box_vis(f"carc_{arc_idx}_{j}", cx + r_arc * math.cos(a), cy + r_arc * math.sin(a),
                                         0.015, EDGE_W, seg, 0.002, LINE, a))
                arc_idx += 1

            if has_N and has_E: draw_arc(vx + JUNCTION_CLEAR_HALF, hy + JUNCTION_CLEAR_HALF, JUNCTION_ARC_R, 180, 270)
            elif has_W and has_S and not has_N and not has_E: draw_arc(vx - 3.5, hy - 3.5, 6.75, 90, 0)

            if has_N and has_W: draw_arc(vx - JUNCTION_CLEAR_HALF, hy + JUNCTION_CLEAR_HALF, JUNCTION_ARC_R, 270, 360)
            elif has_E and has_S and not has_N and not has_W: draw_arc(vx + 3.5, hy - 3.5, 6.75, 180, 90)

            if has_S and has_E: draw_arc(vx + JUNCTION_CLEAR_HALF, hy - JUNCTION_CLEAR_HALF, JUNCTION_ARC_R, 90, 180)
            elif has_N and has_W and not has_S and not has_E: draw_arc(vx - 3.5, hy + 3.5, 6.75, 360, 270)

            if has_S and has_W: draw_arc(vx - JUNCTION_CLEAR_HALF, hy - JUNCTION_CLEAR_HALF, JUNCTION_ARC_R, 0, 90)
            elif has_N and has_E and not has_S and not has_W: draw_arc(vx + 3.5, hy + 3.5, 6.75, 270, 180)

# Donel kavsak ic serit cizgisi (tegete hizali kesikli cember)
r_mid = 6.5
for deg in range(0, 360, 20):
    a = math.radians(deg)
    parts.append(box_vis(f"drb_{deg}", RB[0] + r_mid * math.cos(a),
                         RB[1] + r_mid * math.sin(a),
                         0.015, 0.15, 0.9, 0.002, LINE, a))

# Donel kavsak DIS kenar cizgisi: dort yol agzi acik birakiliyordu, simdi tam cember.
r_edge = RB_R_OUTER - EDGE_INSET
EDGE_ARC_STEP = 4
for a0_deg, a1_deg in ((0, 360),):
    for j in range((a1_deg - a0_deg) // EDGE_ARC_STEP):
        a = math.radians(a0_deg + (j + 0.5) * EDGE_ARC_STEP)
        seg = r_edge * math.radians(EDGE_ARC_STEP) * 1.08
        parts.append(box_vis(f"erb_{a0_deg}_{j}", RB[0] + r_edge * math.cos(a),
                             RB[1] + r_edge * math.sin(a),
                             0.015, EDGE_W, seg, 0.002, LINE, a))

# Yaya gecidi 1: Alt yol (4 genis zebra bandi)
for j in range(4):
    parts.append(box_vis(f"yg_alt_{j}", -8.05 + j * 1.0, 0.0, 0.016,
                         0.55, 6.0, 0.002, LINE))

# Yaya gecidi 2: Sol dikey yol (Sekil 1 uyumlu)
for j in range(4):
    parts.append(box_vis(f"yg_sol_{j}", -14.0, 47.9 + j * 1.0, 0.016,
                         6.0, 0.55, 0.002, LINE))

# Kavsak giris dur cizgileri
parts.append(box_vis("dur_lin_1", 3.6, 1.8, 0.015, 0.40, 3.2, 0.002, LINE))
models.append(static_model("serit_cizgileri", parts))


# ---- Otopark Cepleri (Dik park - sartnameye uygun) ----
parts = []
xm = (PARK_X0 + PARK_X1) / 2
depth = PARK_X1 - PARK_X0
for k in range(PARK_N + 1):     # dik bolme cizgileri
    y = PARK_Y0 + k * PARK_STEP
    parts.append(box_vis(f"pl_{k}", xm, y, 0.015, depth, 0.12, 0.002, LINE))
ytot = PARK_N * PARK_STEP
parts.append(box_vis("pback", PARK_X1, PARK_Y0 + ytot / 2, 0.015,
                     0.12, ytot + 0.12, 0.002, LINE))
for k in range(PARK_N):         # mavi dolgular (arka cizgiyle bitisik)
    yc = PARK_Y0 + (k + 0.5) * PARK_STEP
    parts.append(box_vis(f"pf_{k}", xm + 0.1, yc, 0.011, depth - 0.2,
                         PARK_STEP - 0.4, 0.002, BLUE))
models.append(static_model("otopark", parts))


# ---- Donel Kavsak Yesil Adasi ----
parts = [cyl_vis("green", 0, 0, 0.2, RB_R_GREEN, 0.4, GREEN),
         cyl_col("green_c", 0, 0, 0.2, RB_R_GREEN, 0.4)]
models.append(static_model("kavsak_adasi", parts, RB[0], RB[1], 0))


# ---- Tunel (Mavi Cati, Beyaz Cicekli Kenarlar & Buyuk TÜNEL Yazisi) ----
ty = (TUNNEL_Y0 + TUNNEL_Y1) / 2
tl = TUNNEL_Y1 - TUNNEL_Y0
parts = []
for side, wx in (("sol", TUNNEL_XC - 3.1), ("sag", TUNNEL_XC + 3.1)):
    parts.append(box_vis(f"duvar_{side}", wx, ty, 1.75, 0.25, tl, 3.5, BLUE))
    parts.append(box_col(f"duvar_{side}_c", wx, ty, 1.75, 0.25, tl, 3.5))

# Tavan ve beyaz kenar çerçevesi
parts.append(box_vis("tavan", TUNNEL_XC, ty, 3.6, 6.4, tl, 0.2, BLUE))
parts.append(box_col("tavan_c", TUNNEL_XC, ty, 3.6, 6.4, tl, 0.2))
parts.append(box_vis("tavan_f1", TUNNEL_XC - 3.15, ty, 3.71, 0.15, tl, 0.02, WHITE))
parts.append(box_vis("tavan_f2", TUNNEL_XC + 3.15, ty, 3.71, 0.15, tl, 0.02, WHITE))
parts.append(box_vis("tavan_f3", TUNNEL_XC, TUNNEL_Y0 + 0.08, 3.71, 6.4, 0.15, 0.02, WHITE))
parts.append(box_vis("tavan_f4", TUNNEL_XC, TUNNEL_Y1 - 0.08, 3.71, 6.4, 0.15, 0.02, WHITE))

# Giriş/Çıkış kemer portalları
parts.append(box_vis("portal_s", TUNNEL_XC, TUNNEL_Y0, 3.3, 6.4, 0.3, 0.4, WHITE))
parts.append(box_vis("portal_n", TUNNEL_XC, TUNNEL_Y1, 3.3, 6.4, 0.3, 0.4, WHITE))

# T Ü N E L harfleri (Tavan uzerinde yukardan asagiya beyaz harfler)
let_z = 3.72
# T
parts.append(box_vis("let_T1", TUNNEL_XC, 35.0, let_z, 1.8, 0.3, 0.02, LINE))
parts.append(box_vis("let_T2", TUNNEL_XC, 34.3, let_z, 0.3, 1.4, 0.02, LINE))
# Ü
parts.append(box_vis("let_U1", TUNNEL_XC - 0.75, 31.8, let_z, 0.3, 1.4, 0.02, LINE))
parts.append(box_vis("let_U2", TUNNEL_XC + 0.75, 31.8, let_z, 0.3, 1.4, 0.02, LINE))
parts.append(box_vis("let_U3", TUNNEL_XC, 31.0, let_z, 1.5, 0.3, 0.02, LINE))
parts.append(box_vis("let_U4", TUNNEL_XC - 0.4, 32.7, let_z, 0.25, 0.25, 0.02, LINE))
parts.append(box_vis("let_U5", TUNNEL_XC + 0.4, 32.7, let_z, 0.25, 0.25, 0.02, LINE))
# N
parts.append(box_vis("let_N1", TUNNEL_XC - 0.75, 29.1, let_z, 0.3, 1.6, 0.02, LINE))
parts.append(box_vis("let_N2", TUNNEL_XC + 0.75, 29.1, let_z, 0.3, 1.6, 0.02, LINE))
parts.append(box_vis("let_N3", TUNNEL_XC, 29.1, let_z, 1.6, 0.3, 0.02, LINE, yaw=-0.785))
# E
parts.append(box_vis("let_E1", TUNNEL_XC - 0.6, 26.4, let_z, 0.3, 1.6, 0.02, LINE))
parts.append(box_vis("let_E2", TUNNEL_XC + 0.1, 27.05, let_z, 1.4, 0.3, 0.02, LINE))
parts.append(box_vis("let_E3", TUNNEL_XC - 0.05, 26.4, let_z, 1.1, 0.3, 0.02, LINE))
parts.append(box_vis("let_E4", TUNNEL_XC + 0.1, 25.75, let_z, 1.4, 0.3, 0.02, LINE))
# L
parts.append(box_vis("let_L1", TUNNEL_XC - 0.6, 23.7, let_z, 0.3, 1.6, 0.02, LINE))
parts.append(box_vis("let_L2", TUNNEL_XC + 0.1, 23.0, let_z, 1.4, 0.3, 0.02, LINE))
models.append(static_model("tunel", parts))


# ---- Tabela dokulari (repo gorselleri PNG olarak levhaya giydirilir) ----
# Not: model://textures/... yolu sim.launch.py'nin GZ_SIM_RESOURCE_PATH
# ayariyla cozulur (worlds/ klasoru), boylece her makinede calisir.
def tex_mat(png):
    return ("<material><diffuse>1 1 1 1</diffuse>"
            "<pbr><metal>"
            f"<albedo_map>model://textures/{png}</albedo_map>"
            "<metalness>0.0</metalness></metal></pbr></material>")

def tex_board(n, x, y, z, w, h, png, yaw=0.0):
    return (f'<visual name="{n}"><pose>{x:.3f} {y:.3f} {z:.4f} 0 0 {yaw:.4f}</pose>'
            f'<geometry><box><size>{w:.3f} 0.04 {h:.3f}</size></box></geometry>'
            f'{tex_mat(png)}</visual>')


# ---- Durak Cepleri (Yamuk/Trapez Mavi Zemin + Zemin 'D' Harfi) ----
# (isim, yol_boyu_merkez, yol_kenari, eksen, yon, tabela_x, tabela_y, tabela_yaw)
DURAKLAR = [
    ("durak_sol",  19.0, -17.5, 'y', -1, -20.6, 19.0, 0.0),
    ("durak_orta", 32.5,  21.2, 'y', +1,  24.3, 32.5, math.pi),
    ("durak_alt",   0.0,  -3.5, 'x', -1,   0.0, -6.4, math.pi / 2),
]
N_SLAT, SLAT_D = 5, 0.5          # yamuk: 5 dilim, toplam 2.5 m derinlik
L_LONG, L_SHORT = 8.0, 4.4       # yol kenari (uzun) / arka kenar (kisa)
for name, along, edge, axis, sgn, sx, sy, yaw in DURAKLAR:
    parts = []
    for j in range(N_SLAT):      # yol kenarindan arkaya dogru daralan dilimler
        ln = L_LONG - (L_LONG - L_SHORT) * (j + 0.5) / N_SLAT
        off = edge + sgn * (j + 0.5) * SLAT_D
        if axis == 'y':
            parts.append(box_vis(f"cep{j}", off, along, 0.011,
                                 SLAT_D + 0.02, ln, 0.002, BLUE))
        else:
            parts.append(box_vis(f"cep{j}", along, off, 0.011,
                                 ln, SLAT_D + 0.02, 0.002, BLUE))
    if axis == 'y':
        bx, by = edge + sgn * N_SLAT * SLAT_D / 2, along
    else:
        bx, by = along, edge + sgn * N_SLAT * SLAT_D / 2

    # Zemine dev Beyaz 'D' harfi
    dz = 0.014
    if axis == 'y':
        parts.append(box_vis("d_stem", bx - 0.4, by, dz, 0.3, 2.2, 0.002, LINE))
        parts.append(box_vis("d_top", bx + 0.1, by + 0.95, dz, 1.0, 0.3, 0.002, LINE))
        parts.append(box_vis("d_bot", bx + 0.1, by - 0.95, dz, 1.0, 0.3, 0.002, LINE))
        parts.append(box_vis("d_arc", bx + 0.6, by, dz, 0.3, 1.7, 0.002, LINE))
    else:
        parts.append(box_vis("d_stem", bx, by + 0.4, dz, 2.2, 0.3, 0.002, LINE))
        parts.append(box_vis("d_top", bx + 0.95, by - 0.1, dz, 0.3, 1.0, 0.002, LINE))
        parts.append(box_vis("d_bot", bx - 0.95, by - 0.1, dz, 0.3, 1.0, 0.002, LINE))
        parts.append(box_vis("d_arc", bx, by - 0.6, dz, 1.7, 0.3, 0.002, LINE))

    # Tabela diregi (levhanin alt kenarinda biter) ve levhasi
    parts.append(cyl_vis("direk", sx, sy, 0.79, 0.05, 1.58, (0.4, 0.4, 0.4)))
    parts.append(cyl_col("direk_c", sx, sy, 0.79, 0.05, 1.58))
    parts.append(tex_board("tabela", sx, sy, 1.9, 0.9, 0.65, "durak.png", yaw))
    models.append(static_model(name, parts))


# ---- Engeller: Kırmızı Kutu + Slalom Konileri ----
parts = [box_vis("kutu", 0, 0, 0.5, 0.5, 0.5, 1.0, RED),
         box_col("kutu_c", 0, 0, 0.5, 0.5, 0.5, 1.0)]
models.append(static_model("engel_kutusu", parts, 10.0, 2.7, 0))

for gate_index, (gate_x, gate_y, blocked_side) in enumerate(SLALOM_GATES, start=1):
    parts = []
    for cone_index, offset in enumerate(SLALOM_CONE_OFFSETS, start=1):
        cone_y = blocked_side * offset
        prefix = f"koni_{cone_index}"
        parts.extend([
            cyl_vis(f"{prefix}_base", 0, cone_y, 0.05, 0.22, 0.1, ORANGE),
            cyl_vis(f"{prefix}_body", 0, cone_y, 0.28, 0.16, 0.46, ORANGE),
            cyl_vis(f"{prefix}_stripe", 0, cone_y, 0.35, 0.165, 0.12, CONE_STRIPE),
            cyl_col(f"{prefix}_collision", 0, cone_y, 0.25, 0.18, 0.5),
        ])
    # Tekil koniler aynı taraftan dolaşılabildiği için sık kapılar aracı sırayla iki açıklığa
    # yönlendirir; koniler arası boşluk araç gövdesinin kapının içinden geçmesine izin vermez.
    models.append(static_model(f"koni_{gate_index}", parts, gate_x, gate_y, 0))


# ---- Bariyer Duvarlar (Kirmizi-Beyaz Alternatifli Yol Bariyerleri & Kavisli Koseler) ----
WALL_H, WALL_T = 0.8, 0.20
barrier_idx = [0]

def add_wall_line(parts, x0, y0, x1, y1, seg_len=5.0):
    """Kirmizi-beyaz seritli bariyer. Gorseller parcali (lidar/kamera bunlari
    gorur), carpisma ise hat basina TEK kutu (fizik icin yeterli, performans)."""
    dx, dy = x1 - x0, y1 - y0
    ln = math.hypot(dx, dy)
    if ln < 0.05:
        return
    n_segs = max(1, int(round(ln / seg_len)))
    ux, uy = dx / ln, dy / ln
    yaw = math.atan2(dy, dx)
    step = ln / n_segs
    for idx in range(n_segs):
        cx = x0 + ux * (idx + 0.5) * step
        cy = y0 + uy * (idx + 0.5) * step
        c = BARRIER_RED if (barrier_idx[0] % 2 == 0) else BARRIER_WHITE
        parts.append(box_vis(f"w{barrier_idx[0]}", cx, cy, WALL_H / 2,
                             step + 0.04, WALL_T, WALL_H, c, yaw))
        barrier_idx[0] += 1
    parts.append(box_col(f"wc{barrier_idx[0]}", (x0 + x1) / 2, (y0 + y1) / 2,
                         WALL_H / 2, ln + 0.04, WALL_T, WALL_H, yaw))

def add_wall_arc(parts, cx, cy, r, start_deg, end_deg, step_deg=15.0):
    if start_deg > end_deg and step_deg > 0:
        step_deg = -step_deg
    n_steps = max(1, int(round(abs(end_deg - start_deg) / abs(step_deg))))
    actual_step = (end_deg - start_deg) / n_steps
    for i in range(n_steps):
        a1 = math.radians(start_deg + i * actual_step)
        a2 = math.radians(start_deg + (i + 1) * actual_step)
        p1 = (cx + r * math.cos(a1), cy + r * math.sin(a1))
        p2 = (cx + r * math.cos(a2), cy + r * math.sin(a2))
        add_wall_line(parts, p1[0], p1[1], p2[0], p2[1], seg_len=5.0)

def clip_seg(p0, p1):
    r = RB_R_OUTER + 1.1
    x0, y0 = p0; x1, y1 = p1
    dx, dy = x1 - x0, y1 - y0
    ln = math.hypot(dx, dy)
    ux, uy = dx / ln, dy / ln
    fx, fy = x0 - RB[0], y0 - RB[1]
    b = fx * ux + fy * uy
    disc = b * b - (fx * fx + fy * fy - r * r)
    if disc <= 0:
        return [(p0, p1)]
    s = math.sqrt(disc)
    t1, t2 = -b - s, -b + s
    if t2 <= 0 or t1 >= ln:
        return [(p0, p1)]
    out = []
    if t1 > 0.4:
        out.append(((x0, y0), (x0 + ux * t1, y0 + uy * t1)))
    if t2 < ln - 0.4:
        out.append(((x0 + ux * t2, y0 + uy * t2), (x1, y1)))
    return out

def cut_gaps(a0, a1, gaps):
    segs = [(a0, a1)]
    for g0, g1 in gaps:
        ns = []
        for s0, s1 in segs:
            if g1 <= s0 or g0 >= s1:
                ns.append((s0, s1)); continue
            if g0 > s0 + 0.3:
                ns.append((s0, g0))
            if g1 < s1 - 0.3:
                ns.append((g1, s1))
        segs = ns
    return segs

parts = []
# --walls full|perimeter (STATIK_HARITA_PLANI.md SS4): dis cevre + durak cebi girintileri HER
# ikisinde de kalir (kalici/fiziksel yapilar - gercek pistte de olacaklar). 'none' hicbirini cizmez.
if WALLS_MODE != "none":
    # Dis cevre duzlükleri ve yuvarlatilmis dis koseler
    for (s0, s1) in cut_gaps(-3.8, 52.3, [(13.5, 24.5)]):
        add_wall_line(parts, -17.8, s0, -17.8, s1)              # Sol kenar
    # Sol durak cebi: U seklinde girinti (yan + arka + yan)
    add_wall_line(parts, -17.8, 13.5, -20.9, 13.5)
    add_wall_line(parts, -20.9, 13.5, -20.9, 24.5)
    add_wall_line(parts, -20.9, 24.5, -17.8, 24.5)
    add_wall_arc(parts, -10.5, 52.3, 7.3, 180, 90, 15)          # Sol-Ust kavisli kose
    add_wall_line(parts, -10.5, 59.6, 64.3, 59.6)               # Ust kenar
    add_wall_line(parts, 64.3, 59.6, 64.3, 27.7)                # Sag kenar (otopark)
    add_wall_line(parts, 64.3, 27.7, 40.3, 27.7)                # Otopark alt kenari
    add_wall_line(parts, 40.3, 27.7, 40.3, 3.5)                 # Sag alt kenar
    add_wall_arc(parts, 33.0, 3.5, 7.3, 0, -90, 15)             # Sag-Alt kavisli kose
    for (s0, s1) in cut_gaps(-10.5, 33.0, [(-5.5, 5.5)]):
        add_wall_line(parts, s0, -3.8, s1, -3.8)                # Alt kenar
    # Alt durak cebi: U seklinde girinti (yan + arka + yan)
    add_wall_line(parts, -5.5, -3.8, -5.5, -6.9)
    add_wall_line(parts, -5.5, -6.9, 5.5, -6.9)
    add_wall_line(parts, 5.5, -6.9, 5.5, -3.8)
    add_wall_arc(parts, -10.5, 3.5, 7.3, -90, -180, 15)         # Sol-Alt kavisli kose

    # "Ic" duvarlar (blok kenarlari + donel kavsak yaylari): gercek pistte olmayacaklar
    # (boya sinir), 'perimeter' varyantinda kasitli olarak atilir (SS4).
    if WALLS_MODE == "full":
        # Blok (kaldirim adasi) bariyerleri
        all_blocks = [(cx0, cx1, ry0, ry1)
                      for (cx0, cx1) in BLOCK_COLS for (ry0, ry1) in BLOCK_ROWS]
        all_blocks += EXTRA_BLOCKS
        for (x0, x1, y0, y1) in all_blocks:
            x0i, x1i, y0i, y1i = x0 + 0.25, x1 - 0.25, y0 + 0.25, y1 - 0.25
            west_gaps = []
            if (x0, x1, y0, y1) == (21.2, 33.0, 18.8, 37.0):
                west_gaps = [(27.5, 37.5)]                      # Orta durak cebi girisi
            for (s0, s1) in cut_gaps(y0i, y1i, west_gaps):
                for (a, b) in clip_seg((x0i, s0), (x0i, s1)):
                    add_wall_line(parts, a[0], a[1], b[0], b[1])
            for (a, b) in clip_seg((x1i, y0i), (x1i, y1i)):
                add_wall_line(parts, a[0], a[1], b[0], b[1])
            for (a, b) in clip_seg((x0i, y0i), (x1i, y0i)):
                add_wall_line(parts, a[0], a[1], b[0], b[1])
            for (a, b) in clip_seg((x0i, y1i), (x1i, y1i)):
                add_wall_line(parts, a[0], a[1], b[0], b[1])

    # Orta durak cebi: blok icine girinti (yan + arka) - blok kendisi 'perimeter'de yoksa bile
    # durak cebi girintisi kalir (SS4, bilinclil karar).
    add_wall_line(parts, 21.45, 27.5, 24.6, 27.5)
    add_wall_line(parts, 24.6, 27.5, 24.6, 36.75)

    if WALLS_MODE == "full":
        # Donel kavsak etrafi kavisli bariyerler
        add_wall_arc(parts, RB[0], RB[1], 9.6, 24, 66, 14)
        add_wall_arc(parts, RB[0], RB[1], 9.6, 114, 156, 14)
        add_wall_arc(parts, RB[0], RB[1], 9.6, 204, 246, 14)
        add_wall_arc(parts, RB[0], RB[1], 9.6, 294, 336, 14)

if parts:
    models.append(static_model("bariyerler", parts))


# ---- Trafik Tabelalari (sartname gorselleri doku olarak) ----
def sign(name, x, y, png, size=0.7, yaw=0.0):
    # direk levhanin alt kenarinda biter (levhanin icinden gecmez)
    pole_top = 1.8 - size / 2
    parts = [cyl_vis("direk", 0, 0, pole_top / 2, 0.04, pole_top, (0.4, 0.4, 0.4)),
             cyl_col("direk_c", 0, 0, pole_top / 2, 0.04, pole_top),
             tex_board("levha", 0, 0, 1.8, size, size, png, yaw)]
    models.append(static_model(name, parts, x, y, 0))

# (isim, x, y, doku, yaw) — yaw=0: on yuz +-y yonune, pi/2: +-x yonune bakar
# yaw kurali: K-G yolundaki tabela 0 (yuz +-y), D-B yolundaki pi/2 (yuz +-x)
SIGNS = [
    ("tabela_dur",            3.6,   4.0, "dur.png",                math.pi / 2),
    ("tabela_yaya_1",        -8.0,   4.0, "yaya_gecidi.png",        math.pi / 2),
    ("tabela_yaya_2",       -10.0,  49.0, "yaya_gecidi.png",        0.0),
    ("tabela_ada",            9.5,  10.9, "ada_donunuz.png",        math.pi / 2),
    ("tabela_isikli",        21.9,   5.5, "isikli_isaret.png",      0.0),
    ("tabela_tunel_g",        3.9,  20.5, "tunel.png",              0.0),
    ("tabela_tunel_k",       -4.3,  45.0, "tunel.png",              0.0),
    ("tabela_park_yeri",     51.2,  28.9, "park_yeri.png",          math.pi / 2),
    ("tabela_park_yasak",    30.0,  51.6, "park_yasak.png",         math.pi / 2),
    ("tabela_girisi_yok",    41.7,  35.9, "girisi_olmayan_yol.png", math.pi / 2),
    ("tabela_iki_yon",       32.4,  20.0, "iki_yon.png",            0.0),
    ("tabela_ilerden_saga",  21.9,  44.6, "ilerden_saga.png",       0.0),
    ("tabela_ilerden_sola",   3.6,  44.6, "ilerden_sola.png",       0.0),
    ("tabela_ileri",         -9.9,  19.4, "ileri.png",              0.0),
    ("tabela_ileri_sag",     -4.2,  19.4, "ileri_ve_sag.png",       0.0),
    ("tabela_ileri_sol",     -9.9,  11.4, "ileri_ve_sol.png",       0.0),
    ("tabela_saga_donulmez", 13.5,   4.0, "saga_donulmez.png",      math.pi / 2),
    ("tabela_sola_donulmez", 26.5,  36.3, "sola_donulmez.png",      math.pi / 2),
    ("tabela_saga_mecburi",  32.5,  44.6, "saga_mecburi.png",       0.0),
    ("tabela_sola_mecburi",  -9.9,  44.6, "sola_mecburi.png",       0.0),
    ("tabela_sagdan",        13.5,  27.0, "sagdan_gidiniz.png",     0.0),
    ("tabela_soldan",        27.5,  20.5, "soldan_gidiniz.png",     math.pi / 2),
    ("tabela_serit_saga",    -9.9,  30.0, "serit_saga.png",         0.0),
    ("tabela_serit_sola",    -9.9,   8.0, "serit_sola.png",         0.0),
]
for name, x, y, png, yaw in SIGNS:
    sign(name, x, y, png, 0.7, yaw)

# Trafik isiklari (yaw: lambalarin baktigi yon — 0: -y, pi/2: +x, -pi/2: -x, pi: +y)
def traffic_light(name, x, y, yaw=0.0):
    parts = [cyl_vis("direk", 0, 0, 1.5, 0.05, 3.0, (0.3, 0.3, 0.3)),
             cyl_col("direk_c", 0, 0, 1.5, 0.05, 3.0),
             box_vis("govde", 0, 0, 2.65, 0.28, 0.22, 0.95, (0.1, 0.1, 0.1)),
             box_vis("kirmizi", 0, -0.12, 2.95, 0.2, 0.02, 0.2, RED),
             box_vis("sari", 0, -0.12, 2.65, 0.2, 0.02, 0.2, LINE_YELLOW),
             box_vis("yesil", 0, -0.12, 2.35, 0.2, 0.02, 0.2, GREEN)]
    models.append(static_model(name, parts, x, y, 0, yaw))

traffic_light("trafik_isigi_1", 23.5, 6.5, 0.0)           # kavsak guney girisi (kuzeye gidene)
traffic_light("trafik_isigi_2", 30.5, 19.5, math.pi / 2)  # kavsak dogu girisi (batiya gidene)
traffic_light("trafik_isigi_3", -4.3, 3.9, -math.pi / 2)  # DUR kavsagi (doguya gidene)
traffic_light("trafik_isigi_4", 13.6, 29.5, math.pi)      # kavsak kuzey girisi (guneye gidene)


# ---- Harita uretici (STATIK_HARITA_PLANI.md SS2, --map) ----
def _build_occupancy():
    """'Surulebilir alanin tumleyeni dolu' rasterlestirici: duvar cizmek yerine yol/apron/donel
    kavsak halkasi/durak cepleri BOS, geri kalan HER SEY (bloklar, tunel duvar seritleri,
    tasinabilir nesneler - koni/kutu/tabela hic ciizilmiyor) DOLU. Saf numpy - cv2 BAGIMLILIGI
    EKLENMEZ (bkz. HANDOFF 7. kayit .venv cv2/NumPy sagasi). --map ve --graph oz-denetimi
    (M1) tarafindan paylasilir."""
    import numpy as np

    resolution = 0.1
    origin_x, origin_y = -25.0, -11.0
    margin = 4.0
    x_max, y_max = 64.3, 59.6
    width = int(math.ceil((x_max + margin - origin_x) / resolution))
    height = int(math.ceil((y_max + margin - origin_y) / resolution))

    # occ[row_bottom, col]: 1=dolu (varsayilan), 0=surulebilir. row_bottom 0 = origin_y (guney ucu).
    occ = np.ones((height, width), dtype=np.uint8)

    def col_range(x0, x1):
        c0 = max(0, int(math.floor((x0 - origin_x) / resolution)))
        c1 = min(width, int(math.ceil((x1 - origin_x) / resolution)))
        return c0, c1

    def row_range(y0, y1):
        r0 = max(0, int(math.floor((y0 - origin_y) / resolution)))
        r1 = min(height, int(math.ceil((y1 - origin_y) / resolution)))
        return r0, r1

    def mark_free_box(x0, x1, y0, y1):
        c0, c1 = col_range(x0, x1)
        r0, r1 = row_range(y0, y1)
        occ[r0:r1, c0:c1] = 0

    def mark_occupied_box(x0, x1, y0, y1):
        c0, c1 = col_range(x0, x1)
        r0, r1 = row_range(y0, y1)
        occ[r0:r1, c0:c1] = 1

    for (y, x0, x1) in H_ROADS:
        mark_free_box(x0, x1, y - RW / 2, y + RW / 2)
    for (x, y0, y1) in V_ROADS:
        mark_free_box(x - RW / 2, x + RW / 2, y0, y1)

    ax0, ax1, ay0, ay1 = APRON
    mark_free_box(ax0, ax1, ay0, ay1)

    for (x0, x1, y0, y1) in DURAK_POCKETS:
        mark_free_box(x0, x1, y0, y1)

    # Donel kavsak halkasi (RB_R_ISLAND..RB_R_OUTER surulebilir, ic ada DOLU kalir - varsayilan)
    row_idx, col_idx = np.ogrid[0:height, 0:width]
    world_x = origin_x + (col_idx + 0.5) * resolution
    world_y = origin_y + (row_idx + 0.5) * resolution
    dist = np.sqrt((world_x - RB[0]) ** 2 + (world_y - RB[1]) ** 2)
    occ[(dist >= RB_R_ISLAND) & (dist <= RB_R_OUTER)] = 0
    # Ada: V_ROADS[2] (x=17.7) donel kavsak merkezinden GECIYOR (roads dongusu az once burayi
    # da BOS isaretledi) - ada'yi tekrar DOLU carve et (tunel duvar seritleriyle ayni desen).
    occ[dist < RB_R_ISLAND] = 1

    # Tunel istisnasi: duvar_sol/duvar_sag (asagidaki "Tunel" bolumuyle ayni geometri) yolun
    # ICINE tasar - bu seritler surulebilir isaretlemenin UZERINE tekrar DOLU olarak carve edilir.
    for wx in (TUNNEL_XC - 3.1, TUNNEL_XC + 3.1):
        mark_occupied_box(wx - TUNNEL_WALL_T / 2, wx + TUNNEL_WALL_T / 2, TUNNEL_Y0, TUNNEL_Y1)

    return occ, resolution, origin_x, origin_y, width, height


def generate_static_map(output_prefix):
    import numpy as np

    occ, resolution, origin_x, origin_y, width, height = _build_occupancy()

    # PGM trinary format (map_server): dosyanin 0. satiri haritanin KUZEYI (buyuk y) - occ
    # guneyden-kuzeye dolduruldu, dikeyde ters cevrilir. free=254 (beyaz), dolu=0 (siyah).
    img = np.where(np.flipud(occ) == 0, 254, 0).astype(np.uint8)

    pgm_path = f"{output_prefix}.pgm"
    yaml_path = f"{output_prefix}.yaml"
    with open(pgm_path, "wb") as f:
        f.write(f"P5\n{width} {height}\n255\n".encode("ascii"))
        f.write(img.tobytes())
    with open(yaml_path, "w") as f:
        f.write(f"""image: {os.path.basename(pgm_path)}
resolution: {resolution}
origin: [{origin_x}, {origin_y}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
""")

    png_note = ""
    try:
        from PIL import Image
        Image.fromarray(img, mode="L").save(f"{output_prefix}.png")
        png_note = f" + {output_prefix}.png (gozle kontrol)"
    except ImportError:
        png_note = " (Pillow kurulu degil, .png atlandi - PGM tek gercek cikti)"

    print(f"[harita] {pgm_path} + {yaml_path}{png_note} uretildi "
          f"({width}x{height}px @ {resolution}m/px, origin=({origin_x}, {origin_y}))",
          file=sys.stderr)


# ---- Graf uretici (ROTA_PLANLAYICI_PLANI.md M1, --graph) ----
# Geometri sabitleri: D=5.25 (kavsak kol dugumu merkezden uzaklik), LANE_OFF=RW/4=1.75 (serit
# ofseti, sagdan trafik), MIN_TURN_R=1.9 (aracin min donus yaricapi - t donen kenarlar bunu asla
# ihlal etmemeli).
_GRAPH_D = 5.25
_GRAPH_LANE_OFF = RW / 4
_GRAPH_MIN_TURN_R = 1.9
_GRAPH_RIGHT_R = 2.5
_GRAPH_LEFT_R = 3.5
_GRAPH_RB_ARM_D = 9.5
_GRAPH_RB_R = 6.5
_GRAPH_RB_DELTA_DEG = 30.0
_ARM_DIR = {"N": (0.0, 1.0), "S": (0.0, -1.0), "E": (1.0, 0.0), "W": (-1.0, 0.0)}
_ARM_ANGLE_DEG = {"E": 0.0, "N": 90.0, "W": 180.0, "S": 270.0}
_RB_CCW_ORDER = ["E", "N", "W", "S"]


def _g_rot_cw90(v):
    return (v[1], -v[0])


def _g_rot_ccw90(v):
    return (-v[1], v[0])


def _g_add(a, b):
    return (a[0] + b[0], a[1] + b[1])


def _g_sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def _g_scale(a, s):
    return (a[0] * s, a[1] * s)


def _g_dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def _g_norm(v):
    return math.hypot(v[0], v[1])


def _g_unit(v):
    n = _g_norm(v)
    return (v[0] / n, v[1] / n)


def _g_arm_in_pos(center, arm, dist):
    u = _ARM_DIR[arm]
    base = _g_add(center, _g_scale(u, dist))
    off = _g_scale(_g_rot_cw90(u), -_GRAPH_LANE_OFF)
    return _g_add(base, off)


def _g_arm_out_pos(center, arm, dist):
    u = _ARM_DIR[arm]
    base = _g_add(center, _g_scale(u, dist))
    off = _g_scale(_g_rot_cw90(u), _GRAPH_LANE_OFF)
    return _g_add(base, off)


def _g_resample_polyline(points, step=0.5):
    """Kutuphanesiz kesme-uzunlugu yeniden orneklemesi (yay/egri gorsel/egrilik kontrolu icin)."""
    out = [points[0]]
    for i in range(len(points) - 1):
        p0, p1 = points[i], points[i + 1]
        seg_len = _g_norm(_g_sub(p1, p0))
        if seg_len < 1e-9:
            continue
        n = max(1, int(math.ceil(seg_len / step)))
        for k in range(1, n + 1):
            t = k / n
            out.append((p0[0] + (p1[0] - p0[0]) * t, p0[1] + (p1[1] - p0[1]) * t))
    return out


def _g_arc_points(center, radius, start_deg, end_deg, step_deg=8.0):
    """CCW/CW fark etmeksizin start->end acisal yayini radius yaricapinda orneklenmis nokta
    listesine cevirir (egrilik = 1/radius, uretim ani ozdenetiminde dogrulanir)."""
    if start_deg == end_deg:
        return [(center[0] + radius * math.cos(math.radians(start_deg)),
                  center[1] + radius * math.sin(math.radians(start_deg)))]
    span = end_deg - start_deg
    n = max(1, int(math.ceil(abs(span) / step_deg)))
    pts = []
    for i in range(n + 1):
        a = math.radians(start_deg + span * i / n)
        pts.append((center[0] + radius * math.cos(a), center[1] + radius * math.sin(a)))
    return pts


def _g_fillet_polyline(p1, d1, p2, d2, radius, turn):
    """P1 (teget d1) -> P2 (teget d2) arasi, d1 ve d2 dik oldugunda, verilen sabit yaricapla
    kose (fillet) baglantisi kurar: kosegen kesisim noktasi X bulunur, teget noktalari X'ten
    radius kadar geri/ileri alinir (T1,T2), P1->T1 ve T2->P2 duz baglanti (radius, dogal teget
    uzunlugundan kucuk/buyuk olabilir - LEFT/RIGHT icin farkli sabit yaricaplar boyle baglanir),
    T1->T2 ceyrek cember yayi. turn: 'RIGHT' (merkez sag tarafta) | 'LEFT' (merkez sol tarafta)."""
    v = _g_sub(p2, p1)
    t1 = _g_dot(v, d1)
    t2 = -_g_dot(v, d2)
    x = _g_add(p1, _g_scale(d1, t1))
    T1 = _g_sub(x, _g_scale(d1, radius))
    T2 = _g_add(x, _g_scale(d2, radius))
    n1 = _g_rot_cw90(d1) if turn == "RIGHT" else _g_rot_ccw90(d1)
    center = _g_add(T1, _g_scale(n1, radius))
    a1 = math.degrees(math.atan2(T1[1] - center[1], T1[0] - center[0]))
    a2 = math.degrees(math.atan2(T2[1] - center[1], T2[0] - center[0]))
    # RIGHT donus CW (aci azalir), LEFT donus CCW (aci artar) - 90 derecelik yay secilir.
    if turn == "RIGHT":
        while a2 > a1:
            a2 -= 360.0
    else:
        while a2 < a1:
            a2 += 360.0
    pts = [p1]
    if _g_norm(_g_sub(T1, p1)) > 0.02:
        pts.append(T1)
    pts.extend(_g_arc_points(center, radius, a1, a2, step_deg=8.0))
    if _g_norm(_g_sub(p2, T2)) > 0.02:
        pts.append(T2)
    if _g_norm(_g_sub(p2, pts[-1])) > 0.02:
        pts.append(p2)
    return pts


def _g_bezier_points(p0, d0, p3, n=12):
    """Basit kubik Bezier: kontrol noktalari uc tegetlerinden turetilir (P0 teget d0, P3'e
    dogru yaklasilan teget de d0 ile tutarli baslangic - roundabout ENTER/EXIT icin yeterli,
    egrilik uretim aninda numerik olarak dogrulanir)."""
    dist = _g_norm(_g_sub(p3, p0))
    t = dist / 3.0
    p1 = _g_add(p0, _g_scale(d0, t))
    p2 = _g_sub(p3, _g_scale(d0, t))
    pts = []
    for i in range(n + 1):
        s = i / n
        mt = 1 - s
        x = (mt ** 3) * p0[0] + 3 * (mt ** 2) * s * p1[0] + 3 * mt * (s ** 2) * p2[0] + (s ** 3) * p3[0]
        y = (mt ** 3) * p0[1] + 3 * (mt ** 2) * s * p1[1] + 3 * mt * (s ** 2) * p2[1] + (s ** 3) * p3[1]
        pts.append((x, y))
    return pts


def _g_min_curve_radius(pts):
    """Ardisik uclu noktalarin cevrel cember yaricapindan minimum egrilik yaricapini kestirir
    (duz/yaklasik duz uclulerde sonsuz -> atlanir)."""
    min_r = float("inf")
    for i in range(1, len(pts) - 1):
        a, b, c = pts[i - 1], pts[i], pts[i + 1]
        ab = _g_norm(_g_sub(b, a))
        bc = _g_norm(_g_sub(c, b))
        ac = _g_norm(_g_sub(c, a))
        if ab < 1e-6 or bc < 1e-6 or ac < 1e-6:
            continue
        area2 = abs((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]))
        if area2 < 1e-9:
            continue  # kolineer, yaricap sonsuz
        r = (ab * bc * ac) / (2 * area2)
        min_r = min(min_r, r)
    return min_r


def generate_route_graph(output_path, graph_png=None):
    nodes = {}     # id -> (x, y)
    edges = []     # dict: id, from, to, junction, from_arm, movement, lane_type, polyline
    poi = []

    def add_node(nid, pos):
        nodes[nid] = pos

    def add_edge(eid, frm, to, junction, from_arm, movement, lane_type, polyline):
        assert frm in nodes, f"kenar {eid}: bilinmeyen from dugumu {frm}"
        assert to in nodes, f"kenar {eid}: bilinmeyen to dugumu {to}"
        assert _g_norm(_g_sub(polyline[0], nodes[frm])) < 0.05, f"kenar {eid}: polyline basi dugumle uyusmuyor"
        assert _g_norm(_g_sub(polyline[-1], nodes[to])) < 0.05, f"kenar {eid}: polyline sonu dugumle uyusmuyor"
        for i in range(len(polyline) - 1):
            seg = _g_norm(_g_sub(polyline[i + 1], polyline[i]))
            assert seg > -1e-9, f"kenar {eid}: negatif segment uzunlugu"
        edges.append({"id": eid, "from": frm, "to": to, "junction": junction, "from_arm": from_arm,
                      "movement": movement, "lane_type": lane_type, "polyline": polyline})

    # ---- 1. Kavsak tespiti (H x V kesisimleri) + donel kavsagin ozel-durumu ----
    junctions = {}          # jid -> {"center":(x,y), "hi":hi, "vi":vi, "arms": set(), "roundabout": bool}
    h_stations = {i: [] for i in range(len(H_ROADS))}
    v_stations = {i: [] for i in range(len(V_ROADS))}

    RB_HI, RB_VI = None, None
    for hi, (hy, hx0, hx1) in enumerate(H_ROADS):
        for vi, (vx, vy0, vy1) in enumerate(V_ROADS):
            if not (hx0 <= vx <= hx1 and vy0 <= hy <= vy1):
                continue
            if abs(vx - RB[0]) < 0.01 and abs(hy - RB[1]) < 0.01:
                RB_HI, RB_VI = hi, vi
                continue
            jid = f"J_v{vi}_h{hi}"
            arms = set()
            center = (vx, hy)
            if vy1 - hy > RW / 2:
                arms.add("N")
            if hy - vy0 > RW / 2:
                arms.add("S")
            if hx1 - vx > RW / 2:
                arms.add("E")
            if vx - hx0 > RW / 2:
                arms.add("W")
            junctions[jid] = {"center": center, "hi": hi, "vi": vi, "arms": arms, "roundabout": False}
            h_stations[hi].append((vx, jid))
            v_stations[vi].append((hy, jid))

    assert RB_HI is not None, "donel kavsak (RB) H x V kesisiminde bulunamadi"
    junctions["RB"] = {"center": RB, "hi": RB_HI, "vi": RB_VI, "arms": {"N", "S", "E", "W"},
                        "roundabout": True}
    h_stations[RB_HI].append((RB[0], "RB"))
    v_stations[RB_VI].append((RB[1], "RB"))

    for hi in h_stations:
        h_stations[hi].sort()
    for vi in v_stations:
        v_stations[vi].sort()

    # ---- 2. Komsuluk tablosu: her (kavsak,kol) hangi (kavsak,kol)'e baglanir ----
    # Bir kol'un komsusu yoksa (yolun fiziksel cikmaz ucu, ör. h0'in dogusu) o kol graftan
    # dusurulur - "genis dunya"da var olan asfalt, rota grafinde YOK sayilir.
    neighbor = {}
    for hi, stations in h_stations.items():
        for idx in range(len(stations) - 1):
            _, jid_a = stations[idx]
            _, jid_b = stations[idx + 1]
            if "E" in junctions[jid_a]["arms"] and "W" in junctions[jid_b]["arms"]:
                neighbor[(jid_a, "E")] = (jid_b, "W")
                neighbor[(jid_b, "W")] = (jid_a, "E")
    for vi, stations in v_stations.items():
        for idx in range(len(stations) - 1):
            _, jid_a = stations[idx]
            _, jid_b = stations[idx + 1]
            if "N" in junctions[jid_a]["arms"] and "S" in junctions[jid_b]["arms"]:
                neighbor[(jid_a, "N")] = (jid_b, "S")
                neighbor[(jid_b, "S")] = (jid_a, "N")

    # h4 dogu ucu -> otopark girisi (fiziksel cikmaz degil, apron'a devam eden ozel terminal).
    park_junction = None
    for jid, j in junctions.items():
        if not j["roundabout"] and j["hi"] == 4 and "E" in j["arms"]:
            park_junction = jid
    assert park_junction is not None, "otopark giris kavsagi (h4 uzeri) bulunamadi"
    PARK_NODE = "park_giris"
    PARK_POS = (56.0, 29.75)
    neighbor[(park_junction, "E")] = ("PARK", None)

    # Cikmaz kollari (komsusu olmayan) budanir - "h0'in dogu cikmasi grafa alinmaz" (M1 plani).
    for jid, j in junctions.items():
        if j["roundabout"]:
            continue
        j["arms"] = {a for a in j["arms"] if (jid, a) in neighbor}

    # ---- 3. Kavsak dugumleri (IN/OUT) + STRAIGHT/LEFT/RIGHT hareket kenarlari ----
    for jid, j in junctions.items():
        if j["roundabout"]:
            continue
        center = j["center"]
        for arm in j["arms"]:
            add_node(f"{jid}:{arm}_in", _g_arm_in_pos(center, arm, _GRAPH_D))
            add_node(f"{jid}:{arm}_out", _g_arm_out_pos(center, arm, _GRAPH_D))

        for arm_in in j["arms"]:
            d_in = _g_scale(_ARM_DIR[arm_in], -1.0)
            p_in = nodes[f"{jid}:{arm_in}_in"]
            for arm_out in j["arms"]:
                if arm_out == arm_in:
                    continue
                exit_dir = _ARM_DIR[arm_out]
                p_out = nodes[f"{jid}:{arm_out}_out"]
                if _g_norm(_g_sub(exit_dir, d_in)) < 1e-6:
                    movement = "STRAIGHT"
                    polyline = [p_in, p_out]
                elif _g_norm(_g_sub(exit_dir, _g_rot_cw90(d_in))) < 1e-6:
                    movement = "RIGHT"
                    polyline = _g_fillet_polyline(p_in, d_in, p_out, exit_dir, _GRAPH_RIGHT_R, "RIGHT")
                elif _g_norm(_g_sub(exit_dir, _g_rot_ccw90(d_in))) < 1e-6:
                    movement = "LEFT"
                    polyline = _g_fillet_polyline(p_in, d_in, p_out, exit_dir, _GRAPH_LEFT_R, "LEFT")
                else:
                    continue  # U-donusu (arm_out == opposite ile ayni deger olamaz, guard)
                eid = f"{jid}:{arm_in}_{arm_out}"
                add_edge(eid, f"{jid}:{arm_in}_in", f"{jid}:{arm_out}_out", jid, arm_in, movement,
                         "JUNCTION", polyline)

    # ---- 4. Donel kavsak: radyal IN/OUT + cember uzerinde katilma/ayrilma + CIRCULATE yaylari ----
    rb_center = RB
    for arm in ("N", "E", "S", "W"):
        add_node(f"RB:{arm}_in", _g_arm_in_pos(rb_center, arm, _GRAPH_RB_ARM_D))
        add_node(f"RB:{arm}_out", _g_arm_out_pos(rb_center, arm, _GRAPH_RB_ARM_D))
        theta = _ARM_ANGLE_DEG[arm]
        exit_deg = theta - _GRAPH_RB_DELTA_DEG     # ayrilma (kavsaktan hemen once)
        enter_deg = theta + _GRAPH_RB_DELTA_DEG    # katilma (kavsaktan hemen sonra)
        add_node(f"RB:{arm}_exit", (rb_center[0] + _GRAPH_RB_R * math.cos(math.radians(exit_deg)),
                                     rb_center[1] + _GRAPH_RB_R * math.sin(math.radians(exit_deg))))
        add_node(f"RB:{arm}_enter", (rb_center[0] + _GRAPH_RB_R * math.cos(math.radians(enter_deg)),
                                      rb_center[1] + _GRAPH_RB_R * math.sin(math.radians(enter_deg))))

    for arm in ("N", "E", "S", "W"):
        # ENTER: kol IN dugumu -> cember katilma noktasi (Bezier)
        p_in = nodes[f"RB:{arm}_in"]
        d_in = _g_scale(_ARM_DIR[arm], -1.0)
        p_enter = nodes[f"RB:{arm}_enter"]
        enter_poly = _g_bezier_points(p_in, d_in, p_enter, n=12)
        add_edge(f"RB:{arm}_ENTER", f"RB:{arm}_in", f"RB:{arm}_enter", "RB", arm, "ENTER",
                 "ROUNDABOUT", enter_poly)

        # EXIT: cember ayrilma noktasi -> kol OUT dugumu (Bezier, tegeti tersinden turetilir)
        p_out = nodes[f"RB:{arm}_out"]
        p_exit = nodes[f"RB:{arm}_exit"]
        d_out = _ARM_DIR[arm]
        exit_poly = list(reversed(_g_bezier_points(p_out, _g_scale(d_out, -1.0), p_exit, n=12)))
        add_edge(f"RB:{arm}_EXIT", f"RB:{arm}_exit", f"RB:{arm}_out", "RB", arm, "EXIT",
                 "ROUNDABOUT", exit_poly)

        for pts in (enter_poly, exit_poly):
            r = _g_min_curve_radius(pts)
            assert r >= _GRAPH_MIN_TURN_R - 0.05, f"RB:{arm} ENTER/EXIT egrilik yaricapi ihlali ({r:.2f}m)"

    for i, arm in enumerate(_RB_CCW_ORDER):
        nxt = _RB_CCW_ORDER[(i + 1) % len(_RB_CCW_ORDER)]
        a1 = _ARM_ANGLE_DEG[arm] + _GRAPH_RB_DELTA_DEG
        a2 = _ARM_ANGLE_DEG[nxt] - _GRAPH_RB_DELTA_DEG
        if a2 < a1:
            a2 += 360.0
        arc = _g_arc_points(rb_center, _GRAPH_RB_R, a1, a2, step_deg=8.0)
        add_edge(f"RB:CIRC_{arm}_{nxt}", f"RB:{arm}_enter", f"RB:{nxt}_exit", "RB", arm,
                 "CIRCULATE", "ROUNDABOUT", arc)

    assert _GRAPH_RB_R >= _GRAPH_MIN_TURN_R, "donel kavsak CIRCULATE yaricapi min donus yaricapini ihlal ediyor"

    # ---- 5. Kavsaklar arasi duz yol kenarlari (komsuluk tablosundan, RB dahil genel) ----
    seen_road_pairs = set()
    for (jid_a, arm_a), (jid_b, arm_b) in neighbor.items():
        if jid_b == "PARK":
            continue
        key = tuple(sorted([(jid_a, arm_a), (jid_b, arm_b)]))
        if key in seen_road_pairs:
            continue
        seen_road_pairs.add(key)
        # A'dan B'ye (arm_a yonunde disari) ve B'den A'ya (arm_b yonunde disari) iki ayri serit
        p_a_out = nodes[f"{jid_a}:{arm_a}_out"]
        p_b_in = nodes[f"{jid_b}:{arm_b}_in"]
        add_edge(f"ROAD:{jid_a}_{arm_a}>{jid_b}_{arm_b}", f"{jid_a}:{arm_a}_out", f"{jid_b}:{arm_b}_in",
                 None, arm_a, "STRAIGHT", "ROAD", [p_a_out, p_b_in])
        p_b_out = nodes[f"{jid_b}:{arm_b}_out"]
        p_a_in = nodes[f"{jid_a}:{arm_a}_in"]
        add_edge(f"ROAD:{jid_b}_{arm_b}>{jid_a}_{arm_a}", f"{jid_b}:{arm_b}_out", f"{jid_a}:{arm_a}_in",
                 None, arm_b, "STRAIGHT", "ROAD", [p_b_out, p_a_in])

    # ---- 6. Otopark girisi (h4 dogu ucu, terminal - donus kenari yok) ----
    add_node(PARK_NODE, PARK_POS)
    p_park_out = nodes[f"{park_junction}:E_out"]
    add_edge(f"ROAD:{park_junction}_E>PARK", f"{park_junction}:E_out", PARK_NODE, None, "E",
             "STRAIGHT", "PARK", [p_park_out, PARK_POS])
    poi.append({"node": PARK_NODE, "type": "PARK_ENTRANCE", "name": "otopark"})

    # ---- 7. Durak cepleri: iki dugum arasinda paralel alternatif zincir (nodeA -> stop -> nodeB),
    # bir sonraki kavsagi atlayarak birlesir (1.9m yaricapla kavsaktan hemen once donus imkansiz -
    # bkz. M1 plani "Durak cepleri"). Uc cep de mevcut ROAD kenarlarinin (adim 5) ayni dugum
    # ciftini paralel alternatif olarak kullanir; Dijkstra'da direkt kenarla yarisir.
    DURAK_CHAINS = [
        ("durak_sol", "J_v0_h2", "N", "J_v0_h1", "S", (-19.35, 19.0)),
        ("durak_orta", "RB", "N", "J_v2_h1", "S", (23.025, 32.125)),
        ("durak_alt", "J_v1_h3", "E", "J_v2_h3", "W", (0.0, -5.35)),
    ]
    for name, jid_a, arm_a, jid_b, arm_b, stop_pos in DURAK_CHAINS:
        stop_id = f"{name}:stop"
        add_node(stop_id, stop_pos)
        p_a_out = nodes[f"{jid_a}:{arm_a}_out"]
        p_b_in = nodes[f"{jid_b}:{arm_b}_in"]
        add_edge(f"DURAK:{name}_in", f"{jid_a}:{arm_a}_out", stop_id, None, arm_a, None, "DURAK",
                 [p_a_out, stop_pos])
        add_edge(f"DURAK:{name}_out", stop_id, f"{jid_b}:{arm_b}_in", None, arm_b, None, "DURAK",
                 [stop_pos, p_b_in])
        poi.append({"node": stop_id, "type": "PASSENGER", "name": name})

    # ---- 8. Oz-denetimler ----
    # 8a. Kenar uc noktalari <-> dugum eslesmesi zaten add_edge icinde dogrulandi.
    # 8b. Butun poligon (arc/bezier dahil) noktalari statik haritanin surulebilir hucresinde mi?
    occ, resolution, origin_x, origin_y, occ_w, occ_h = _build_occupancy()

    def _is_free(pt):
        c = int((pt[0] - origin_x) / resolution)
        r = int((pt[1] - origin_y) / resolution)
        if c < 0 or c >= occ_w or r < 0 or r >= occ_h:
            return False
        return occ[r, c] == 0

    off_track = []
    for e in edges:
        for pt in e["polyline"]:
            if not _is_free(pt):
                off_track.append((e["id"], pt))
    if off_track:
        sample = off_track[:5]
        raise AssertionError(f"{len(off_track)} rota noktasi surulemez hucrede (ilk 5: {sample})")

    # 8c. Baglantililik: donel kavsak + tum kavsaklarin en az bir giren + bir cikan kenari olmali.
    has_in = {nid: False for nid in nodes}
    has_out = {nid: False for nid in nodes}
    for e in edges:
        has_out[e["from"]] = True
        has_in[e["to"]] = True
    for nid in nodes:
        if nid == PARK_NODE or nid.endswith(":stop"):
            continue  # terminal dugumler: sadece giren kenar beklenir
        assert has_in[nid] or has_out[nid], f"dugum {nid} hic bir kenara bagli degil"

    # ---- 9. YAML yaz ----
    import yaml as _yaml

    def _fmt_pt(p):
        return [round(p[0], 3), round(p[1], 3)]

    doc = {
        "frame": "map",
        "version": 1,
        "nodes": [{"id": nid, "x": round(pos[0], 3), "y": round(pos[1], 3)} for nid, pos in nodes.items()],
        "edges": [{
            "id": e["id"], "from": e["from"], "to": e["to"],
            "junction": e["junction"], "from_arm": e["from_arm"], "movement": e["movement"],
            "lane_type": e["lane_type"], "polyline": [_fmt_pt(p) for p in e["polyline"]],
        } for e in edges],
        "poi": poi,
    }
    os.makedirs(os.path.dirname(os.path.abspath(output_path)) or ".", exist_ok=True)
    with open(output_path, "w") as f:
        f.write("# uretici: generate_track.py --graph (ROTA_PLANLAYICI_PLANI.md M1) - elle DUZENLEMEYIN.\n")
        f.write("# Sinirlama: durak cebi sonrasi ilk kavsakta donus rotalanamaz (1.9m min donus \n")
        f.write("# yaricapi - cep, bir sonraki kavsagi atlayarak birlesir).\n")
        _yaml.safe_dump(doc, f, allow_unicode=True, sort_keys=False)

    n_junctions = sum(1 for j in junctions.values() if not j["roundabout"])
    print(f"[graf] {output_path}: {n_junctions} kavsak + 1 donel kavsak, {len(nodes)} dugum, "
          f"{len(edges)} kenar, {len(poi)} POI uretildi.", file=sys.stderr)

    # ---- 10. Debug overlay PNG ----
    if graph_png:
        try:
            from PIL import Image, ImageDraw
        except ImportError:
            print("[graf] Pillow kurulu degil, --graph-png atlandi.", file=sys.stderr)
            return
        img = Image.new("RGB", (occ_w, occ_h), (0, 0, 0))
        px = img.load()
        for r in range(occ_h):
            for c in range(occ_w):
                v = 255 if occ[occ_h - 1 - r, c] == 0 else 40
                px[c, r] = (v, v, v)
        img = img.convert("RGB")
        draw = ImageDraw.Draw(img)

        def to_px(pt):
            c = (pt[0] - origin_x) / resolution
            r = occ_h - 1 - (pt[1] - origin_y) / resolution
            return (c, r)

        color_by_lane = {"ROAD": (0, 160, 255), "JUNCTION": (255, 200, 0), "ROUNDABOUT": (255, 0, 200),
                          "DURAK": (0, 220, 0), "PARK": (255, 80, 80)}
        for e in edges:
            color = color_by_lane.get(e["lane_type"], (255, 255, 255))
            pts = [to_px(p) for p in e["polyline"]]
            for i in range(len(pts) - 1):
                draw.line([pts[i], pts[i + 1]], fill=color, width=1)
        for nid, pos in nodes.items():
            x, y = to_px(pos)
            draw.ellipse([x - 1.5, y - 1.5, x + 1.5, y + 1.5], fill=(255, 255, 255))
        img.save(graph_png)
        print(f"[graf] {graph_png} (debug overlay) uretildi.", file=sys.stderr)


if _args.map is not None:
    generate_static_map(_args.map)
    sys.exit(0)

if _args.graph is not None:
    generate_route_graph(_args.graph, _args.graph_png)
    sys.exit(0)

# ---- Dunya Iskeleti (SDF Çıktısı) ----
print(f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="track_world">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <!-- GPS (navsat) sensoru icin dunya orijininin cografi koordinati -->
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>40.9517</latitude_deg>
      <longitude_deg>29.4058</longitude_deg>
      <elevation>120.0</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <attenuation>
        <range>1000</range>
        <constant>0.9</constant>
        <linear>0.01</linear>
        <quadratic>0.001</quadratic>
      </attenuation>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane><normal>0 0 1</normal><size>200 200</size></plane>
          </geometry>
          <surface>
            <friction><ode><mu>100</mu><mu2>50</mu2></ode></friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry>
            <plane><normal>0 0 1</normal><size>200 200</size></plane>
          </geometry>
          {mat(GROUND)}
        </visual>
      </link>
    </model>

{chr(10).join(models)}

  </world>
</sdf>""")
