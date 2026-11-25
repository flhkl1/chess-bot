"""B-wood graveyard options (analysis only). For board BI at the suggested off-centre station and at dead centre:
 maps of reachable table cells (pawn+queen placed on the table at <= 15 deg) and of cells where the clock BUTTON is pressable;
 then, for pitch = base+12 mm and base+4 mm, the best slot grid together with a RELOCATED own clock (button reachable) under
   A: the current 2.44 m table, other boards and their clocks where they are;
   B: an unlimited table (other boards/clocks/table end removed): the most reach allows.
 prints GO json lines and, with --sketch, an ASCII sketch of the best B layout."""
import sys, json, gc, time, importlib.util as u, numpy as np
from pathlib import Path
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("gd", ROOT + "/ik_chess/scripts/graveyard_design.py"); G = u.module_from_spec(sp); sp.loader.exec_module(G)
R = G.R
J = G.J
from ik_chess.geometry import piece_footprint
from ik_chess.motion import Skills
SUG = {0: -165, 1: -160, 2: -180, 3: -180, 4: -185, 5: -180, 6: -180, 7: -180}
RES = 5.0
X0, X1, Y0, Y1 = 0.0, 4200.0, 0.0, J["table"]["y1"]            # B: table extended in +x (to 4.2 m) for the upper bound
NX, NY = int((X1 - X0) / RES), int((Y1 - Y0) / RES)

def rect_mask(rects, pad=0.0):
    m = np.zeros((NY, NX), bool)
    for (x0, x1, y0, y1) in rects:
        ix0, ix1 = max(int((x0 - pad - X0) / RES), 0), min(int(np.ceil((x1 + pad - X0) / RES)), NX)
        iy0, iy1 = max(int((y0 - pad - Y0) / RES), 0), min(int(np.ceil((y1 + pad - Y0) / RES)), NY)
        m[iy0:iy1, ix0:ix1] = True
    return m

def best_grid(valid, pitch_mm, patterns=((4, 4), (2, 8), (8, 2), (3, 6), (6, 3), (5, 4), (4, 5), (2, 9), (9, 2), (3, 5), (5, 3))):
    """valid: bool map (NY, NX) of slot centres. Max over patterns / offsets of the number of valid slots of an axis-aligned grid (capped at 16)."""
    p = int(np.ceil(pitch_mm / RES))
    best = (0, None)
    for nc, nr in patterns:
        h, w = NY - (nr - 1) * p, NX - (nc - 1) * p
        if h <= 0 or w <= 0:
            continue
        cnt = np.zeros((h, w), np.int16)
        for i in range(nc):
            for j in range(nr):
                cnt += valid[j * p: j * p + h, i * p: i * p + w]
        k = np.unravel_index(np.argmax(cnt), cnt.shape)
        n = int(min(cnt[k], 16))
        if n > best[0]:
            best = (n, dict(cols=nc, rows=nr, x0=float(X0 + k[1] * RES), y0=float(Y0 + k[0] * RES), pitch=round(p * RES, 1)))
    return best

def maps(bi, dxm, theta=None):
    w, L, bd = R.make(bi, theta=theta)
    mo = Skills(w, 0, log=None)
    kin = w.kins[0]
    pan = np.asarray(mo.kin.pan_xy) * 1000.0 + np.array([dxm, 0.0])
    gh = {t: mo.spec(n)[1] for t, n in (("pawn", next(n for n in w.names if "_P_" in n)), ("queen", next(n for n in w.names if "_Q_" in n)))}
    fp = max(piece_footprint(L.piece_set).values()) * 1000.0
    STEP = 20.0
    xs = np.arange(X0 + 10, 2440.0, STEP); ys = np.arange(Y0 + 10, Y1, STEP)
    reach = np.zeros((len(ys), len(xs)), bool); btn = np.zeros((len(ys), len(xs)), bool)
    for iy, y in enumerate(ys):
        for ix, x in enumerate(xs):
            d = np.array([x, y]) - pan
            th_ = np.deg2rad(L.robots[0][2]); fwd_ = np.array([-np.sin(th_), np.cos(th_)]); lft_ = np.array([-fwd_[1], fwd_[0]])
            v_, u_ = float(d @ fwd_), float(d @ lft_)
            if np.linalg.norm(d) > 500 or v_ < -110 or (abs(u_) < 90 and abs(v_) < 100):
                continue
            tgt = np.array([x / 1000.0 - dxm / 1000.0, y / 1000.0])
            ok = True
            for typ in ("pawn", "queen"):
                if G.tilt_ok(kin, tgt, gh[typ] + 0.0008) is None:
                    ok = False; break
            reach[iy, ix] = ok
            btn[iy, ix] = R.button_reachable_xy(w, L, tgt)
    out = (xs, ys, reach, btn, fp, bd, L, w)
    return out

def upsample(coarse, xs, ys):
    full = np.zeros((NY, NX), bool)
    for iy, y in enumerate(ys):
        for ix, x in enumerate(xs):
            if coarse[iy, ix]:
                a0, a1 = int((x - 10 - X0) / RES), int((x + 10 - X0) / RES)
                b0, b1 = int((y - 10 - Y0) / RES), int((y + 10 - Y0) / RES)
                full[b0:b1, a0:a1] = True
    return full


def run(bi, dxm, theta=None, tag=''):
    xs, ys, reach, btn, fp, bd, L, w = maps(bi, dxm, theta)
    reach_full, btn_full = upsample(reach, xs, ys), upsample(btn, xs, ys)
    row = bd["row"]; seam = J["table"]["y1"] / 2
    bds = sorted(J["boards"], key=lambda b: (b["row"], b["index"]))
    own = bds[bi]
    own_clock = next(c for c in J["clocks"] if c["board"] == f"row{row}_{own['index']}")
    s_btn = (own_clock["robot_button_xy"][1] - own_clock["y"])          # button offset from the clock centre along y (toward the seam)
    rect_own = (own["x_left"], own["x_right"], min(own["y_near"], own["y_far"]), max(own["y_near"], own["y_far"]))
    other_boards = [(b["x_left"], b["x_right"], min(b["y_near"], b["y_far"]), max(b["y_near"], b["y_far"])) for b in bds if b is not own]
    other_clocks = [(c["x"] - c["size_mm"][0] / 2, c["x"] + c["size_mm"][0] / 2, c["y"] - c["size_mm"][1] / 2, c["y"] + c["size_mm"][1] / 2) for c in J["clocks"] if c["board"] != own_clock["board"]]
    band = [(60.0, 4300.0, min(b["y0"] for b in J["beams"]) - 8, max(b["y1"] for b in J["beams"]) + 8)]
    xx = X0 + (np.arange(NX) + 0.5) * RES; yy = Y0 + (np.arange(NY) + 0.5) * RES
    side = (yy[:, None] < seam) if row == 1 else (yy[:, None] > seam)
    side = np.broadcast_to(side, (NY, NX))
    cw, ch = own_clock["size_mm"][0], own_clock["size_mm"][1]
    for variant in ("A_current_table", "B_unlimited_table"):
        blocked = [rect_own] + band + ([] if variant.startswith("B") else other_boards + other_clocks)
        edge = (4, 2430, 10, 1210) if variant.startswith("A") else (4, 4190, 10, 1210)
        for plabel, extra in (("pitch_base+12", 12.0), ("pitch_base+4", 4.0)):
            pitch = fp + extra; rad = fp / 2 + 3
            occ = rect_mask(blocked, pad=rad)
            occ0 = rect_mask(blocked)
            outside = ~((xx[None, :] > edge[0] + rad) & (xx[None, :] < edge[1] - rad) & (yy[:, None] > edge[2] + rad) & (yy[:, None] < edge[3] - rad))
            base_valid = reach_full & ~occ & ~outside & side
            best = (-1, None)
            for cx in sorted(set(list(np.arange(60.0, edge[1] - cw / 2, 10.0)) + [own_clock['x']])):
                for cy in sorted(set(list(np.arange(edge[2] + ch / 2, edge[3] - ch / 2, 20.0)) + [own_clock['y']])):
                    if (row == 1 and cy > seam) or (row == 2 and cy < seam):
                        continue
                    by = cy + s_btn
                    ib, jb = int((cx - X0) / RES), int((by - Y0) / RES)
                    if not btn_full[jb, ib]:
                        continue
                    crect = (cx - cw / 2 - 4, cx + cw / 2 + 4, cy - ch / 2 - 4, cy + ch / 2 + 4)
                    if (rect_mask([crect]) & occ0).any():
                        continue
                    valid = base_valid & ~rect_mask([crect], pad=rad)
                    n, g = best_grid(valid, pitch)
                    dist = float(np.hypot(cx - (L.robots[0][0] * 1000 + dxm), cy - J["table"]["y1"] / 2))
                    key = (n, -dist)
                    if best[1] is None or key > best[1][0]:
                        best = (n, ((n, -dist), dict(clock=(float(cx), float(cy)), grid=g)))
            res = dict(board=bi, row=row, index=own["index"], station_dx_mm=dxm, base_yaw=theta, variant=variant + tag, pitch=plabel, pitch_mm=round(pitch, 1), slots=max(best[0], 0))
            if best[1] is not None:
                info = best[1][1]; res.update(info)
                g = info["grid"]
                if g:
                    xmax = max(g["x0"] + (g["cols"] - 1) * g["pitch"], info["clock"][0] + cw / 2)
                    res["max_x_needed_mm"] = round(float(xmax + rad), 0); res["beyond_own_board_mm"] = round(float(xmax + rad - own["x_right"]), 0)
            else:
                res["note"] = "no feasible clock position (button reachable) in this variant"
            print("GO", json.dumps(res), flush=True)
    del w; gc.collect()

def sketch(bi, dxm):
    """ASCII sketch (20 mm per character, +x to the right, the seam at the bottom for row 1 / top for row 2): the board's own row side around its station."""
    xs, ys, reach, btn, fp, bd, L, w = maps(bi, dxm)
    row = bd["row"]; seam = J["table"]["y1"] / 2
    bds = sorted(J["boards"], key=lambda b: (b["row"], b["index"]))
    st = bd["centre_x"] + dxm
    x_lo, x_hi = max(0, st - 300), min(2440, st + 800)
    y_lo, y_hi = (0, seam + 40) if row == 1 else (seam - 40, J["table"]["y1"])
    S = 20.0
    cols = int((x_hi - x_lo) / S); rows = int((y_hi - y_lo) / S)
    def reach_at(x, y):
        ix = int(round((x - 10) / 20)); iy = int(round((y - 10) / 20))
        return 0 <= iy < reach.shape[0] and 0 <= ix < reach.shape[1] and reach[iy, ix]
    out = []
    for r in range(rows):
        y = y_hi - (r + 0.5) * S if row == 1 else y_lo + (r + 0.5) * S
        line = ""
        for c in range(cols):
            x = x_lo + (c + 0.5) * S
            ch = "+" if reach_at(x, y) else " "
            free = True
            for b in bds:
                if b["x_left"] <= x <= b["x_right"] and min(b["y_near"], b["y_far"]) <= y <= max(b["y_near"], b["y_far"]):
                    ch = ("b" if reach_at(x, y) else "B") if b is bds[bi] else "X"; free = False
            for k in J["clocks"]:
                if abs(x - k["x"]) <= k["size_mm"][0] / 2 and abs(y - k["y"]) <= k["size_mm"][1] / 2:
                    ch = "C" if k["board"] == f"row{row}_{bd['index']}" else "c"; free = False
            for bm in J["beams"]:
                if bm["y0"] - 8 <= y <= bm["y1"] + 8 or (554.6 <= y <= 664.6):
                    ch = "="; free = False
            if abs(y - seam) < S / 2 and abs(x - st) < S:
                ch = "A"
            line += ch
        out.append(line)
    print("GSK", f"board {bi} (row {row} #{bd['index']}, {bd['square_mm']} mm squares) at station x = {st:.0f} mm (dx {dxm:+.0f}); x {x_lo:.0f}..{x_hi:.0f} mm, {S:.0f} mm per char; seam = bottom/top edge")
    print("GSK", "legend: A arm base  b/B own board square reachable/unreachable  X other board  C/c own/other clock  = beams and channel  + free table cell the arm can reach (graveyard candidate)  blank = free but unreachable")
    for l in out:
        print("GSK", l)
    del w; gc.collect()


if __name__ == "__main__":
    if sys.argv[1:2] == ["sketch"]:
        sketch(int(sys.argv[2]), float(sys.argv[3]))
        sys.exit(0)
    if sys.argv[1:2] == ["facing"]:
        for bi in [int(a) for a in sys.argv[2:]]:
            bd_ = sorted(J["boards"], key=lambda b: (b["row"], b["index"]))[bi]
            run(bi, 0.0, theta=(-182.5 if bd_["row"] == 1 else -2.5), tag="_arm_faces_board")
        sys.exit(0)
    for bi in [int(a) for a in sys.argv[1:] if a.isdigit()] or range(8):
        for dxm in (SUG[bi], 0.0):
            run(bi, dxm)
