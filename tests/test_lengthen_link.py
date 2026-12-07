"""Tests for hardware/so101_long_print/tools/lengthen_link.py (needs trimesh numpy scipy shapely; skipped otherwise)."""
import pathlib, sys
import numpy as np, pytest
trimesh = pytest.importorskip("trimesh"); pytest.importorskip("shapely")
KIT = pathlib.Path(__file__).resolve().parents[1] / "hardware/so101_long_print"
sys.path.insert(0, str(KIT / "tools"))
import lengthen_link as L




def test_box_stretch_exact():
    box = trimesh.creation.box(extents=(100, 20, 10))
    out, x0 = L.lengthen(box, 7.3, 25.0, 0)
    r = L.check(box, out, x0, 25.0, 0)
    assert r["ok"] and r["watertight"] and r["winding"]
    assert abs(out.volume - 100 * 20 * 10 - 20 * 10 * 25) < 1e-6
    assert abs(np.ptp(out.vertices[:, 0]) - 125) < 1e-9


def test_ends_are_rigid_copies():
    """Every original vertex is kept bit for bit on its side of the cut, only translated: interfaces are preserved."""
    m = trimesh.creation.icosphere(subdivisions=3, radius=30.0)
    out, x0 = L.lengthen(m, 1.234, 40.0, 0)
    lo = out.vertices[out.vertices[:, 0] < x0 - 1e-6]; hi = out.vertices[out.vertices[:, 0] > x0 + 40 + 1e-6]
    a = m.vertices[m.vertices[:, 0] < x0]; b = m.vertices[m.vertices[:, 0] > x0] + [40, 0, 0]
    key = lambda v: v[np.lexsort(v.T)]
    assert np.allclose(key(lo), key(a)) and np.allclose(key(hi), key(b))
    assert out.is_watertight and out.is_winding_consistent


@pytest.mark.parametrize("name", ["Upper_arm_SO101", "Under_arm_SO101"])
def test_stock_link_plus_50_matches_the_upstream_plus50_variant_ends(name):
    st = trimesh.load(KIT / f"upstream/SO-ARM100/STL/SO101/Individual/{name}.stl", force="mesh")
    ext = sorted(trimesh.load(KIT / "upstream/rabhishek100/stl_files/so101_extended/SO101_extended_links_mod.stl", force="mesh")
                 .split(only_watertight=False), key=lambda p: -p.extents.max())[0 if name.startswith("Upper") else 1]
    delta = float(np.ptp(ext.vertices[:, 0]) - np.ptp(st.vertices[:, 0]))
    assert 49.9 < delta < 50.4
    cand = L.candidates(st, 0)
    assert cand, "no stable cut found"
    out, x0 = L.lengthen(st, cand[len(cand) // 2][0], delta, 0)
    assert L.check(st, out, x0, delta, 0)["ok"]
    from scipy.spatial import cKDTree
    best = 9e9
    for ang, ax in ((0, [1, 0, 0]), (180, [1, 0, 0]), (180, [0, 1, 0]), (180, [0, 0, 1])):   # upstream may be rotated 180 degrees
        g = out.copy(); g.apply_transform(trimesh.transformations.rotation_matrix(np.radians(ang), ax, point=out.bounds.mean(0)))
        g.apply_translation(ext.bounds[0] - g.bounds[0])
        pa, _ = trimesh.sample.sample_surface(g, 20000); pb, _ = trimesh.sample.sample_surface(ext, 20000)
        end = (pa[:, 0] < ext.bounds[0][0] + 35) | (pa[:, 0] > ext.bounds[1][0] - 35)
        best = min(best, float(cKDTree(pb).query(pa[end])[0].mean()))
    assert best < 1.0   # mean surface distance of the two end zones to the upstream +50 variant mesh, mm (measured 0.4-0.5)


def test_final_long_links_have_the_chosen_lengths():
    """The shipped links must be upper arm stock + 140 mm = 282.2 mm (with the spring ear), forearm stock + 150 mm = 280.7 mm (57 mm study, #31); watertight; laid flat."""
    for name, length in (("Upper_arm_SO101_plus140_spring", 282.2), ("Under_arm_SO101_plus150", 280.7)):
        m = trimesh.load(KIT / f"stl/long_arm/{name}.stl", force="mesh")
        assert m.is_watertight and m.is_winding_consistent and m.volume > 0
        assert abs(m.extents.max() - length) < 0.3, (name, m.extents)
        assert m.bounds[0][2] == pytest.approx(0.0, abs=1e-6)


def test_spring_anchor_meshes_and_hook_points():
    """Anchors sit at the arm agent's hook points (world frame of so101_ext125/150.xml, mm) and parts stay watertight; pins stay inside the arm's width."""
    import json
    for f in ("Rotation_Pitch_SO101_springpost", "Upper_arm_SO101_plus140_spring"):
        m = trimesh.load(KIT / f"stl/springs/{f}.stl", force="mesh"); assert m.is_watertight and m.is_winding_consistent
    w = trimesh.load(KIT / "stl/springs/world/arm_hook_posts_world.stl", force="mesh")
    base = trimesh.load(KIT / "stl/springs/world/base_anchor_features_world.stl", force="mesh")
    for mesh, hook in ((w, (44.2, 174.6)), (base, (-40.8, 156.6))):
        assert mesh.contains([[hook[0], -18.3, hook[1]]]).all(), "the hook point must lie on the pin axis, inside the pin"
    arm = trimesh.load(KIT / "stl/springs/world/Upper_arm_SO101_plus140_spring_world.stl", force="mesh")
    assert arm.bounds[0][1] > -36.5      # pin tip y = -34 (flange), arm rail outer face -31.8


def test_split_links_fit_the_mk3s_straight_and_match_the_one_piece_link():
    """Two-piece links (#60): every piece fits the Prusa MK3S+ bed (250 x 210) straight with >= 10 mm margin (and a 180 x 180 bed), pieces are
    watertight, the splice has 4 plates and 8 bolts, and the assembled link deviates from the one-piece STL by no more than the screw-head counterbores."""
    import json
    spec = json.load(open(KIT / "tools/split_spec.json"))
    assert len(spec) == 2
    for key, d in spec.items():
        for n, e in d["piece_extents_on_bed_mm"].items():
            assert e[0] <= 160 and e[1] <= 160, (key, n, e)            # 180 x 180 bed with 10 mm margin
            assert e[0] <= 230 and e[1] <= 190                           # MK3S+ with 10 mm margin
        assert d["plate"]["count"] == 4 and d["bolt"]["count_per_rail"] * len(d["rails"]) == 8
        # bearing-type splice (#67): 8 steel dowel pins per link, printed 2.85 mm, reamed to 3.0 mm
        assert d["dowel"]["count_per_rail"] * len(d["rails"]) == 8 and d["dowel"]["printed_hole"] < 3.0 <= d["dowel"]["ream_to"] and d["plate"]["length"] >= 116 and d["tenon"]["length"] >= 16
        assert all(d["check"]["watertight"]) and d["check"]["max_dev_mm"] < 3.5 and d["check"]["mean_dev_mm"] < 0.05
        for n in ("A", "B"):
            m = trimesh.load(KIT / f"stl/split/{key}_split_{n}.stl", force="mesh")
            assert m.is_watertight and m.volume > 0 and m.bounds[0].min() == pytest.approx(0.0, abs=1e-6)


def test_leader_forearm_elbow_piece_has_a_layer_plane_orientation():
    """NOT USED since the leader stays stock (kept in stl/candidates/leader_long_not_used/); #67: the elbow-end forearm piece (horn-screw holes) is also provided standing on its cheek face (y up), so the hand load on the horn holes lies in the layer plane."""
    m = trimesh.load(KIT / "stl/candidates/leader_long_not_used/Under_arm_SO101_plus150_split_A_yup.stl", force="mesh")
    assert m.is_watertight and m.volume > 0 and m.bounds[0].min() == pytest.approx(0.0, abs=1e-6)
    assert abs(m.extents[2] - 64.5) < 0.6 and abs(m.extents[1] - 24.0) < 0.6 and m.extents[0] <= 160     # 64.5 mm tall (the cheek plane is the bed), footprint 156 x 24


def test_leader_upper_arm_shoulder_piece_has_a_layer_plane_orientation():
    """NOT USED since the leader stays stock (kept in stl/candidates/leader_long_not_used/); #67: the shoulder-end upper-arm piece B (horn-hole prong and spring ear) is also provided standing on its cheek face (lift axis up, ear pin pointing up)."""
    m = trimesh.load(KIT / "stl/candidates/leader_long_not_used/Upper_arm_SO101_plus140_spring_split_B_yup.stl", force="mesh")
    assert m.is_watertight and m.volume > 0 and m.bounds[0].min() == pytest.approx(0.0, abs=1e-6)
    assert abs(m.extents[0] - 158.0) < 0.6 and abs(m.extents[2] - 69.5) < 0.6 and m.extents[0] <= 160     # lift axis (69.5 mm incl. the ear pin) is up
