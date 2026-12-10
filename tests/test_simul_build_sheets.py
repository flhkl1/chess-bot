"""Guards for the simul build package (docs/SIMUL_BUILD_GUIDE.md and sheets A to D), audit 3 N7.
 * check_geometry.py: the sheets' constants equal layout_10ft_D.json and no sheet code hand-types a value the file holds;
 * stamp_rev.py --check: every rev label, minimum HFOV and insert count in the guide is generated from the file / parts_check_rev3.json;
 * table_layout.guide_matches(): the guide's totals equal the scripts' (power_parts.py, whole_build()).
The geometry file is geom10's (PR #594): from the checkout, else LAYOUT, else fetched from geom10's branch; the test skips only when none of these works."""
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "docs" / "simul_build" / "src"
LAYOUT = Path(os.environ.get("LAYOUT") or ROOT / "hardware" / "simul_rail" / "layout_10ft_D.json")


@pytest.fixture(scope="module")
def layout(tmp_path_factory):
    """the file from the checkout; until PR #594 merges it is fetched from geom10's branch (LAYOUT_REF, default origin/geom10/layout-10ft-D)"""
    if LAYOUT.exists():
        return LAYOUT
    ref = os.environ.get("LAYOUT_REF", "geom10/layout-10ft-D")
    out = tmp_path_factory.mktemp("layout") / "layout_10ft_D.json"
    try:
        subprocess.run(["git", "fetch", "-q", "origin", ref], cwd=ROOT, check=True, timeout=120)
        out.write_text(subprocess.run(["git", "show", "FETCH_HEAD:hardware/simul_rail/layout_10ft_D.json"], cwd=ROOT, check=True, capture_output=True, text=True, timeout=60).stdout)
    except Exception as e:  # no network or no such ref
        pytest.skip(f"layout_10ft_D.json not in this checkout and not fetchable ({e}); set LAYOUT")
    return out


def _run(args, layout):
    env = dict(os.environ, LAYOUT=str(layout), MPLBACKEND="Agg")
    return subprocess.run([sys.executable, *args], cwd=SRC, env=env, capture_output=True, text=True, timeout=120)


def test_check_geometry(layout):
    r = _run(["check_geometry.py"], layout)
    assert r.returncode == 0, r.stdout + r.stderr


def test_rev_labels_generated(layout):
    r = _run(["stamp_rev.py", "--check"], layout)
    assert r.returncode == 0, r.stdout + r.stderr


def test_guide_totals_match_scripts():
    sys.path.insert(0, str(SRC))
    import table_layout as TL
    assert TL.guide_matches(str(ROOT / "docs" / "SIMUL_BUILD_GUIDE.md")) == []
