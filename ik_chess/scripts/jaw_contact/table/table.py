"""Coverage table for PR #368 (the user's decision): per piece set x piece x heading x direction, the release and transport outcomes on integ's soft baseline tree (e3f1c84a, soft jaws, mu 0.3) and stiff train tree (a4fdcde4, stiff pads, mu 0.8).
Inputs: rstree2_{bs,tr}_<set>_<piece>.log (signed in-jaw slip, release, transport), rstree3_... (adds the peak tilt change over the carry; knights and pawns). Output: table.md (+ table.csv)."""
import json, glob, os, re, csv, collections
D = os.environ.get("D") or os.path.expanduser("~/.cache/claude-scratch/contact")      # the directory with the rstree*_{bs,tr}_*.log inputs; table.md/csv are written there (D=out on GitHub)
SETS = ["fide_c02", "polyhaven_staunton", "kripner", "uscf_regulation", "wood_war_admiral_44", "club_3in", "measured"]
TYPES = ["king", "queen", "rook", "bishop", "knight", "pawn"]
HEADS = [30, 90, 150, 210, 270, 330]
KICK_BUDGET, RETREAT_LIMIT, CARRY_SLIP_MAX, PIVOT_MAX = 1.7, 1.0, 8.0, 5.0       # mm, mm, mm (#217 band gate), deg (#217 band gate)


def parse(path):
    cells = {}
    if not os.path.exists(path):
        return None
    cell = None; plan = None
    for l in open(path):
        l = l.rstrip("\n")
        m = re.match(r"CELL (\S+) (\S+) (\S+) mu(\S+) heading (\d+) dir (\d)", l)
        if m:
            cell = (int(m.group(5)), int(m.group(6))); plan = None; cells[cell] = dict(); continue
        if not l.startswith("RS ") or cell is None:
            continue
        try:
            d = json.loads(l[3:])
        except Exception:
            continue
        if "plan" in d:
            cells[cell]["plan"] = d["plan"]
        elif "ok" in d:
            cells[cell]["res"] = d
    return cells


def classify(res):
    if res is None:
        return "no data", []
    if not res.get("ok"):
        w = str(res.get("why", ""))
        if "IK infeasible" in w or "no collision-free" in w or "no clear transport" in w:
            return "unreachable", []
        return "FAIL: " + w[:60], ["fail"]
    issues = []
    rm = res.get("piece_xy_moved_during_retreat_mm")
    if rm is not None and rm > RETREAT_LIMIT:
        issues.append(f"retreat {rm:.1f} mm")
    kick = res.get("kick_open_to_retreat_mm", res.get("piece_xy_moved_open_to_retreat_mm"))
    if kick is not None and kick > KICK_BUDGET:
        issues.append(f"release shift {kick:.1f} mm")
    cs = res.get("carry_slip_mm")
    if cs is not None and cs > CARRY_SLIP_MAX:
        issues.append(f"carry slip {cs:.1f} mm")
    pv = res.get("pivot_deg")
    if pv is not None and pv > PIVOT_MAX:
        issues.append(f"pivot {pv:.1f} deg")
    return ("OK" if not issues else "issue: " + ", ".join(issues)), issues


def sev(cls, issues):
    if cls.startswith("FAIL"):
        return 3
    return {"OK": 0, "unreachable": 0, "no data": -1}.get(cls, len(issues) and 1)


rows = []; worse = []; better = []; notcov = []
for st in SETS:
    for ty in TYPES:
        if st == "measured" and ty != "pawn":
            notcov.append((st, ty, "the team's measured set holds only the pawn profile (calib/piece_profiles.json)"))
            continue
        out = {}
        for tree in ("bs", "tr"):
            p3 = f"{D}/rstree3_{tree}_{st}_{ty}.log"; p2 = f"{D}/rstree2_{tree}_{st}_{ty}.log"
            c3, c2 = parse(p3), parse(p2)
            out[tree] = (c2, c3)
        if out["bs"][0] is None and out["tr"][0] is None:
            notcov.append((st, ty, "no sweep output (job missing)")); continue
        for h in HEADS:
            for dr in (0, 1):
                rec = {}
                for tree in ("bs", "tr"):
                    c2, c3 = out[tree]
                    r2 = (c2 or {}).get((h, dr), {}).get("res"); r3 = (c3 or {}).get((h, dr), {}).get("res")
                    r = r2 if r2 is not None else r3      # the soft half comes from rs_soft_all.sh (rstree3_bs_* only): fall back to the rstree3 result
                    cls, iss = classify(r)
                    rec[tree] = dict(cls=cls, issues=iss, r=r, r3=r3)
                b, t = rec["bs"], rec["tr"]
                tr_ = t["r"] or {}; bs_ = b["r"] or {}
                rows.append(dict(set=st, piece=ty, heading=h, dir=dr,
                                 soft=b["cls"], stiff=t["cls"],
                                 soft_retreat=bs_.get("piece_xy_moved_during_retreat_mm"), stiff_retreat=tr_.get("piece_xy_moved_during_retreat_mm"),
                                 soft_release_shift=bs_.get("kick_open_to_retreat_mm", bs_.get("piece_xy_moved_open_to_retreat_mm")), stiff_release_shift=tr_.get("kick_open_to_retreat_mm", tr_.get("piece_xy_moved_open_to_retreat_mm")),
                                 soft_slipz_put=bs_.get("slip_z_putdown_mm"), stiff_slipz_put=tr_.get("slip_z_putdown_mm"), soft_slipz_peak=bs_.get("slip_z_peak_mm"), stiff_slipz_peak=tr_.get("slip_z_peak_mm"),
                                 soft_pivot_release=bs_.get("pivot_deg"), stiff_pivot_release=tr_.get("pivot_deg"),
                                 soft_pivot_peak_carry=(b["r3"] or {}).get("pivot_max_carry_deg"), stiff_pivot_peak_carry=(t["r3"] or {}).get("pivot_max_carry_deg")))
                sb, sn = sev(b["cls"], b["issues"]), sev(t["cls"], t["issues"])
                tag = f"{st} {ty} h{h} d{dr}"
                if sb >= 0 and sn >= 0:
                    if sn > sb:
                        worse.append((tag, b["cls"], t["cls"]))
                    elif sn < sb:
                        better.append((tag, b["cls"], t["cls"]))

with open(f"{D}/table.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)

cnt = collections.Counter()
for r in rows:
    cnt[(r["soft"].split(":")[0], r["stiff"].split(":")[0])] += 1
with open(f"{D}/table.md", "w") as f:
    f.write("# #368 coverage table: release and transport, soft baseline (e3f1c84a, mu 0.3) vs stiff train (a4fdcde4, mu 0.8)\n\n")
    f.write(f"Cells: {len(rows)} (set x piece x heading x direction). Sets: {', '.join(SETS)}; pieces: {', '.join(TYPES)} ('measured': pawn only); headings {HEADS}; both directions.\n\n")
    f.write("Counts (soft class -> stiff class): " + "; ".join(f"{a}->{b}: {n}" for (a, b), n in sorted(cnt.items())) + "\n\n")
    f.write(f"## WORSE under stiff ({len(worse)})\n" + "\n".join(f"- {t}: soft {a} | stiff {b}" for t, a, b in worse) + "\n\n")
    f.write(f"## BETTER under stiff ({len(better)})\n" + "\n".join(f"- {t}: soft {a} | stiff {b}" for t, a, b in better) + "\n\n")
    f.write("## Knights: the planner's warAdmiral knight_f3 press table (#261, #368; their trace, not this sweep) - FLAG for the user's mu 0.8 decision\n"
            "More jaw friction makes the knight's press into the board and the TCP drop after the jaws open WORSE (the knight can no longer slide up in the jaws): mu 0.3: tilt 17.2 deg, board force 10.5 N, TCP drop 1.10 mm; mu 0.6: 18.2 deg, 21.2 N, 4.16 mm; mu 1.2: 14.2 deg, 21.1 N, 4.80 mm; soft jaw loop at mu 0.3: 16.8 deg, 4.0 N, 3.24 mm. #368 sets mu 0.8, between the mu 0.6 and 1.2 rows, so a knight put-down under #368 is expected to press about 21 N and drop about 4-5 mm (the matrix invariant no_release_dip gates at 0.1 mm); the planner is building an opt-in guarded touch-down. "
            "The knight rows of the table below are release/transport outcomes of this sweep; they do not measure the press force.\n\n")
    f.write("## Quantities: 'pivot' = tilt change since the close (the piece's vertical axis in the gripper frame now vs at the close), NOT the planner's absolute in-jaw tilt; do not compare the two directly.\n\n")
    f.write("## Not covered\n" + "\n".join(f"- {s} {t}: {why}" for s, t, why in notcov) + "\n")
print(open(f"{D}/table.md").read()[:3000])
