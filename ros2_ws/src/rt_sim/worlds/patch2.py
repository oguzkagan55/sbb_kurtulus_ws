import math

def process_file():
    with open("generate_track.py", "r") as f:
        lines = f.readlines()

    # Find the H_ROADS loop
    start_idx = -1
    for i, line in enumerate(lines):
        if line.startswith("for ri, (y, x0, x1) in enumerate(H_ROADS):"):
            start_idx = i
            break
            
    end_idx = -1
    for i, line in enumerate(lines):
        if line.startswith("# Donel kavsak ic serit cizgisi"):
            end_idx = i
            break

    new_code = """for ri, (y, x0, x1) in enumerate(H_ROADS):
    blocks = []
    blocks_neg = []
    blocks_pos = []
    for (vx, vy0, vy1) in V_ROADS:
        if x0 - 1 <= vx <= x1 + 1 and vy0 - 3.6 <= y <= vy1 + 3.6:
            blocks.append((vx - 5.5, vx + 5.5))
            if vy0 < y - 3.6: blocks_neg.append((vx - 5.5, vx + 5.5))
            if vy1 > y + 3.6: blocks_pos.append((vx - 5.5, vx + 5.5))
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
            blocks.append((hy - 5.5, hy + 5.5))
            if hx0 < x - 3.6: blocks_neg.append((hy - 5.5, hy + 5.5))
            if hx1 > x + 3.6: blocks_pos.append((hy - 5.5, hy + 5.5))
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

            if has_N and has_E: draw_arc(vx + 5.5, hy + 5.5, 2.25, 180, 270)
            elif has_W and has_S and not has_N and not has_E: draw_arc(vx - 3.5, hy - 3.5, 6.75, 90, 0)
            
            if has_N and has_W: draw_arc(vx - 5.5, hy + 5.5, 2.25, 270, 360)
            elif has_E and has_S and not has_N and not has_W: draw_arc(vx + 3.5, hy - 3.5, 6.75, 180, 90)
            
            if has_S and has_E: draw_arc(vx + 5.5, hy - 5.5, 2.25, 90, 180)
            elif has_N and has_W and not has_S and not has_E: draw_arc(vx - 3.5, hy + 3.5, 6.75, 360, 270)
            
            if has_S and has_W: draw_arc(vx - 5.5, hy - 5.5, 2.25, 0, 90)
            elif has_N and has_E and not has_S and not has_W: draw_arc(vx + 3.5, hy + 3.5, 6.75, 270, 180)

"""

    with open("generate_track.py", "w") as f:
        f.writelines(lines[:start_idx])
        f.write(new_code)
        f.writelines(lines[end_idx:])

process_file()
