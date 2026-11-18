"""Tests for hardware/so101_extended_print/tools/lengthen_link.py (needs trimesh numpy scipy shapely; skipped otherwise)."""
import pathlib, sys
import numpy as np, pytest
trimesh = pytest.importorskip("trimesh"); pytest.importorskip("shapely")
KIT = pathlib.Path(__file__).resolve().parents[1] / "hardware/so101_extended_print"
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
def test_stock_link_plus_50_matches_upstream_extended_ends(name):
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
    assert best < 1.0   # mean surface distance of the two end zones to the upstream Extended mesh, mm (measured 0.4-0.5)


def test_final_long_links_have_the_chosen_lengths():
    """The shipped links must be stock + 125 mm: upper 267.2 mm, forearm 255.7 mm (57 mm study, #31), watertight, laid flat (z = 24-25 mm)."""
    for name, length in (("Upper_arm_SO101_plus125", 267.2), ("Under_arm_SO101_plus125", 255.7)):
        m = trimesh.load(KIT / f"stl/long_arm/{name}.stl", force="mesh")
        assert m.is_watertight and m.is_winding_consistent and m.volume > 0
        assert abs(m.extents.max() - length) < 0.3, (name, m.extents)
        assert m.bounds[0][2] == pytest.approx(0.0, abs=1e-6) and m.extents[2] < 26
