"""Read-only pre-motion checks (smoke-test stages 1-2): stub bus, no hardware, no MuJoCo."""
import chess
import pytest

from real import preflight_checks as P
from real.config import Config


class Bus:
    """A lerobot bus that records every call: the checks may only call sync_read."""
    def __init__(self, over=None):
        self.calls = []
        self.regs = {"Status": 0, "Torque_Limit": 1000, "Torque_Enable": 1, "Present_Temperature": 35, "Present_Voltage": 120,
                     "Present_Load": 10, "Present_Position": 2048}
        self.over = over or {}

    def sync_read(self, reg, normalize=True, num_retry=0):
        self.calls.append(reg)
        return {j: self.over.get((reg, j), self.regs[reg]) for j in P.JOINTS}

    def __getattr__(self, name):
        raise AssertionError(f"read-only check called bus.{name}")


CFG = Config(torque_limit_expected={j: 1000 for j in P.JOINTS})


def test_a_healthy_arm_passes_and_only_reads():
    bus = Bus()
    problems, lines = P.hardware_check(bus, CFG)
    assert problems == [] and len(lines) == 7 and set(bus.calls) >= {"Status", "Torque_Limit", "Torque_Enable"}


@pytest.mark.parametrize("over,needle", [
    ({("Status", "elbow_flex"): 0x20}, "elbow_flex: Status"),
    ({("Torque_Limit", "wrist_flex"): 200}, "Torque_Limit 200"),
    ({("Present_Temperature", "shoulder_lift"): 65}, "shoulder_lift: 65 C"),
    ({("Present_Voltage", "gripper"): 75}, "7.5 V"),
    ({("Torque_Enable", "gripper"): 0}, "only some joints"),
])
def test_every_anomaly_is_a_failure(over, needle):
    problems, _ = P.hardware_check(Bus(over), CFG)
    assert any(needle in p for p in problems), problems


def test_missing_calibration_file_is_named(tmp_path):
    cfg = Config(board_model=str(tmp_path / "nope.json"), setup={"wrist_housing": {"box_cam_mm": [0] * 6}}, hand_eye=str(tmp_path / "he.json"))
    problems, _ = P.calibration_files(cfg)
    assert any("board model" in p for p in problems) and any("WITHOUT the housing" in p for p in problems)


class Reader:
    thr = 90.0
    def white(self, s): return s["L"] > self.thr


def test_the_read_is_shown_against_the_expected_position_and_disagreement_fails():
    b = chess.Board()
    seen = {chess.square_name(s): dict(L=180.0 if p.color else 30.0, conf=0.9) for s, p in b.piece_map().items()}
    problems, lines = P.describe_read(b, seen, Reader())
    assert problems == [] and "32 pieces seen" in lines[-1]
    del seen["e2"]
    seen["e5"] = dict(L=180.0, conf=0.9)
    problems, _ = P.describe_read(b, seen, Reader())
    assert any(p.startswith("e2") for p in problems) and any(p.startswith("e5") for p in problems)


def test_the_run_log_carries_load_torque_and_status_at_a_lower_rate(tmp_path):
    import json
    import numpy as np
    from real.driver import MockDriver
    from real.recorder import Recorder
    d = MockDriver(np.zeros(6))
    rec = Recorder(tmp_path, None, driver=d, telemetry_every=5, session="t")
    for i in range(12):
        rec.on_replay("tick", (i, np.zeros(6), np.zeros(6)))
    rec.close()
    rows = [json.loads(l) for l in open(tmp_path / "t" / "joints.jsonl")]
    with_t = [r["i"] for r in rows if "load" in r]
    assert with_t == [0, 5, 10]
    r = rows[0]
    assert len(r["load"]) == len(r["torque"]) == len(r["status"]) == 6


def test_a_glitching_telemetry_read_does_not_stop_the_log(tmp_path):
    import json
    import numpy as np
    from real.recorder import Recorder

    class Bad:
        def read_telemetry(self):
            raise ConnectionError("no status packet")
    rec = Recorder(tmp_path, None, driver=Bad(), telemetry_every=1, session="t")
    rec.on_replay("tick", (0, np.zeros(6), np.zeros(6)))
    rec.close()
    r = json.loads(open(tmp_path / "t" / "joints.jsonl").readline())
    assert "telemetry_error" in r and "cmd" in r
