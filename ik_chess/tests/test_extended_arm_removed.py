"""The 50 mm "extended" arm (+50/+50 mm links) was removed on 2026-12-03 (user decision: only the long arm stays).
Old input that still names it must fail with one clear message; it must NOT be mapped silently to another arm."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import geometry, scene  # noqa: E402

MSG = "the 50 mm extended arm was removed on 2026-12-03; use 'long'"


@pytest.mark.parametrize("old", ["extended", "extended6dof", "extended_xj100"])
def test_old_extended_arm_ids_raise_the_removal_message(old):
    with pytest.raises(ValueError, match="was removed on 2026-12-03; use 'long'") as e:
        scene.arm_name(old)
    assert str(e.value) == MSG


def test_every_entry_point_refuses_the_old_id():
    with pytest.raises(ValueError, match="use 'long'"):
        scene.arm_xml("extended")
    with pytest.raises(ValueError, match="use 'long'"):
        geometry.layout_for(0.04, "extended")
    with pytest.raises(ValueError, match="use 'long'"):
        geometry.default_square("extended")


def test_the_make_arm_presets_no_longer_have_it():
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "robot" / "arms"))
    import make_arm
    assert "extended" not in make_arm.PRESETS and "long" in make_arm.PRESETS


def test_the_defaults_are_the_long_arm_and_its_57_mm_board():
    from simtest.cases import Case, gen_case
    assert Case(seed=1).arm == "long" and Case(seed=1).square == 0.057
    assert gen_case(1).arm == "long"
    assert geometry.default_square("long") == 0.057
    from real.config import Config
    assert Config().arm == "long"
