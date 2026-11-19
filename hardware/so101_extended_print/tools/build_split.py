"""Build the two-piece (spliced) versions of both long links into stl/split/ plus split_spec.json and an assembled-vs-one-piece check.
Pieces are rotated so the long axis lies along the bed X and dropped to z = 0 (same layer direction as the one-piece links).
usage: build_split.py   (Python 3.12 venv with trimesh numpy scipy shapely manifold3d)"""
import json, pathlib, sys, numpy as np, trimesh
ROOT = pathlib.Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT/"tools")); import split_link as SL
LINKS = {"Upper_arm_SO101_plus140_spring": dict(src="stl/long_arm/Upper_arm_SO101_plus140_spring.stl", lc=124.2, name="upper arm (+140 mm, with the spring ear)"),
         "Under_arm_SO101_plus150": dict(src="stl/long_arm/Under_arm_SO101_plus150.stl", lc=140.4, name="forearm (+150 mm)")}
out = ROOT/"stl/split"; (out/"assembled").mkdir(parents=True, exist_ok=True); spec = {}
def to_bed(m, F):
    """rotate a piece in the part's frame so the long axis is X, then drop to the origin"""
    q = m.copy()
    if F.a == 1: q.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2, [0, 0, 1]))
    q.apply_translation(-q.bounds[0]); return q
for key, c in LINKS.items():
    m = trimesh.load(ROOT/c["src"], force="mesh"); A, B, tp, bp, sp, F = SL.split(m, c["lc"]); rep, asm = SL.check(m, A, B, tp, bp)
    A.export(out/f"assembled/{key}_split_A_assembled.stl"); B.export(out/f"assembled/{key}_split_B_assembled.stl")
    trimesh.util.concatenate(tp + bp).export(out/f"assembled/{key}_splice_plates_assembled.stl"); asm.export(out/f"assembled/{key}_assembled_split.stl")
    to_bed(A, F).export(out/f"{key}_split_A.stl"); to_bed(B, F).export(out/f"{key}_split_B.stl")
    if key.startswith("Upper_arm"):
        # NOT USED (the leader stays stock, user decision): shoulder-end piece B (the horn-hole prong AND the spring ear) for a long LEADER: standing on the +y cheek face (lift axis up, ear pin pointing up), same reason as the forearm piece
        q = to_bed(B, F); q.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])); q.apply_translation(-q.bounds[0]); q.export(ROOT/"stl/candidates/leader_long_not_used"/f"{key}_split_B_yup.stl")
    if key.startswith("Under_arm"):
        # elbow-end piece for the LEADER (and optionally the follower): printed standing on its y = 0 face (the cheek plane flat on the bed) so the hand load on the horn-screw holes
        # lies in the layer plane instead of across the layers (structural finding, issue #67); round vertical holes, supports under the far cheek
        q = to_bed(A, F); q.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0])); q.apply_translation(-q.bounds[0]); q.export(ROOT/"stl/candidates/leader_long_not_used"/f"{key}_split_A_yup.stl")
    # plates laid out on one small plate: top plates (counterbores up) and bottom plates, flat
    plates = []; x = 0.0
    for p in tp + bp:
        q = to_bed(p, F); q.apply_translation([0, x - q.bounds[0][1], 0]); plates.append(q); x = q.bounds[1][1] + 6.0
    pl = trimesh.util.concatenate(plates); pl.apply_translation(-pl.bounds[0]); pl.export(out/f"{key}_splice_plates.stl")
    pieces = {n: to_bed(x_, F).extents.round(1).tolist() for n, x_ in (("A", A), ("B", B))}
    spec[key] = dict(link=c["name"], source=c["src"], cut_long_coordinate_mm=c["lc"], long_axis=("y" if F.a == 1 else "x"), width_axis=("x" if F.w == 0 else "y"),
                     rails=sp, plate=dict(length=SL.PL, thickness=SL.TP, gap=SL.G, count=4), dowel=dict(size="3 mm steel dowel pin, 22 mm long", printed_hole=SL.DOWEL_HOLE_D, ream_to=3.0, count_per_rail=4, offsets_from_cut=list(SL.DOWEL_DX)), bolt=dict(size="M3 x 20 socket cap, nyloc M3", hole=SL.HOLE_D, counterbore=[SL.CB_D, SL.CB_H], nut_pocket_af=SL.NUT_AF + 0.1, nut_pocket_depth=SL.NUT_H, count_per_rail=4, offsets_from_cut=list(SL.BOLT_DX)),
                     tenon=dict(length=SL.TEN_L, height=SL.TEN_H), piece_extents_on_bed_mm=pieces, check=rep)
    print(key, pieces, {k: (round(v, 3) if isinstance(v, float) else v) for k, v in rep.items()})
json.dump(spec, open(ROOT/"tools/split_spec.json", "w"), indent=1)
