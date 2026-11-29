"""set_gains.py against a fake bus (#141): refuses with torque on, the dry run writes nothing, a read-back mismatch fails loudly with torque still off, --restore is 16 / 32, only the named joints get new
P / D, goal = present is written before torque is enabled. No hardware, no lerobot import."""
import pytest

from real import set_gains as G


class FakeBus:
    def __init__(self, torque=None, drop_writes=()):
        self.reg = {n: {"P_Coefficient": 16, "D_Coefficient": 32, "Torque_Enable": 0, "Present_Position": 2000 + 10 * i, "Goal_Position": 0} for i, n in enumerate(G.NAMES)}
        for n in (torque or ()):
            self.reg[n]["Torque_Enable"] = 1
        self.drop = set(drop_writes)
        self.log = []

    def read(self, reg, name, normalize=False, num_retry=0):
        return self.reg[name][reg]

    def write(self, reg, name, value, normalize=False):
        self.log.append(("write", reg, name, value))
        if (reg, name) not in self.drop:
            self.reg[name][reg] = value

    def enable_torque(self, names, num_retry=0):
        self.log.append(("enable", tuple(names)))
        for n in names:
            self.reg[n]["Torque_Enable"] = 1


ARM = ["shoulder_lift", "elbow_flex"]


def quiet(*a, **k):
    pass


def test_refuses_when_any_servo_has_torque_on_and_writes_nothing():
    bus = FakeBus(torque=["gripper"])
    with pytest.raises(G.GainError, match="torque is ON"):
        G.set_gains(bus, ARM, 32, 64, out=quiet)
    assert bus.log == []


def test_dry_run_writes_nothing_and_prints_current_and_planned():
    bus = FakeBus(); lines = []
    before = G.set_gains(bus, ARM, 32, 64, dry_run=True, out=lines.append)
    assert bus.log == [] and before == {"shoulder_lift": (16, 32), "elbow_flex": (16, 32)}
    assert any("P  16 D  32  ->  P  32 D  64" in l for l in lines) and any("nothing written" in l for l in lines)


def test_read_back_mismatch_fails_loudly_and_never_enables_torque():
    bus = FakeBus(drop_writes=[("P_Coefficient", "elbow_flex")])
    with pytest.raises(G.GainError, match="read-back mismatch on elbow_flex"):
        G.set_gains(bus, ARM, 32, 64, out=quiet)
    assert not any(e[0] == "enable" for e in bus.log) and all(bus.reg[n]["Torque_Enable"] == 0 for n in G.NAMES)
    assert not any(e[1] == "Goal_Position" for e in bus.log if e[0] == "write")


def test_restore_is_16_and_32_and_excludes_p_d():
    assert G.resolve_values(True, None, None) == (16, 32)
    with pytest.raises(ValueError):
        G.resolve_values(True, 32, None)
    bus = FakeBus()
    for n in ARM:
        bus.reg[n]["P_Coefficient"], bus.reg[n]["D_Coefficient"] = 32, 64
    G.set_gains(bus, ARM, *G.resolve_values(True, None, None), out=quiet)
    assert all((bus.reg[n]["P_Coefficient"], bus.reg[n]["D_Coefficient"]) == (16, 32) for n in ARM)


def test_only_the_named_joints_get_new_gains_and_goal_is_present_before_torque():
    bus = FakeBus()
    G.set_gains(bus, ["elbow_flex"], 24, 48, out=quiet)
    gain_writes = [e for e in bus.log if e[0] == "write" and e[1] in ("P_Coefficient", "D_Coefficient")]
    assert {e[2] for e in gain_writes} == {"elbow_flex"}
    for n in G.NAMES:
        want = (24, 48) if n == "elbow_flex" else (16, 32)
        assert (bus.reg[n]["P_Coefficient"], bus.reg[n]["D_Coefficient"]) == want
    goals = [i for i, e in enumerate(bus.log) if e[0] == "write" and e[1] == "Goal_Position"]
    enable = [i for i, e in enumerate(bus.log) if e[0] == "enable"]
    assert len(goals) == 6 and len(enable) == 1 and max(goals) < enable[0]
    assert all(bus.reg[n]["Goal_Position"] == bus.reg[n]["Present_Position"] and bus.reg[n]["Torque_Enable"] == 1 for n in G.NAMES)


def test_declined_confirmation_writes_nothing_and_bad_arguments_are_rejected():
    bus = FakeBus()
    with pytest.raises(G.GainError, match="not confirmed"):
        G.set_gains(bus, ARM, 32, 64, confirm=lambda: False, out=quiet)
    assert bus.log == []
    for bad in ((None, 64), (32, None), (0, 64), (32, 255), (31.5, 64)):
        with pytest.raises(ValueError):
            G.resolve_values(False, *bad)
    with pytest.raises(ValueError):
        G.set_gains(FakeBus(), ["not_a_joint"], 32, 64, out=quiet)
