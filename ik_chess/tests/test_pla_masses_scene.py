"""The long-arm sim model uses the PLA link masses from hardware/so101_extended_print/masses_pla.json (#136); IK_PLA_MASSES=0 restores the generator's masses."""
import sys
from pathlib import Path
import mujoco
import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "src" / "robot" / "arms"))
import pla_masses  # noqa: E402
from ik_chess import scene  # noqa: E402


def _mass(xml, body):
    m = mujoco.MjModel.from_xml_path(str(xml))
    return float(m.body_mass[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, body)])


def test_long_arm_uses_pla_masses(monkeypatch):
    monkeypatch.delenv("IK_PLA_MASSES", raising=False)
    monkeypatch.delenv("IK_SLIM_TIPS", raising=False)
    want = pla_masses.load_masses()
    xml = scene.arm_xml("ext:140,150")
    for b in ("shoulder", "upper_arm", "lower_arm"):
        assert _mass(xml, b) == pytest.approx(want[b], rel=1e-4), b


def test_switch_off_restores_generator_masses(monkeypatch):
    monkeypatch.setenv("IK_PLA_MASSES", "0")
    xml = scene.arm_xml("ext:140,150")
    assert "_pla" not in xml.name
    monkeypatch.delenv("IK_PLA_MASSES")
    assert _mass(xml, "upper_arm") != pytest.approx(pla_masses.load_masses()["upper_arm"], rel=1e-3)
