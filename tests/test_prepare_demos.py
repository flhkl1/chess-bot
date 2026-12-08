"""Own-demo preparation, checked on Kripner's simulated demos (which carry ground-truth stage marks)."""

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
VLA = Path(os.environ.get("VLA_CHESS", ROOT / "third_party" / "vla-chess"))
sys.path[:0] = [str(ROOT / "src" / "policy"), str(ROOT / "src" / "robot"), str(VLA)]
if not VLA.exists():
    pytest.skip("needs Kripner's vla-chess (third_party/vla-chess or $VLA_CHESS), which is not vendored in this repo", allow_module_level=True)


@pytest.fixture(scope="module")
def sim_demos(tmp_path_factory):
    """4 demos from Kripner's randomized expert, the first 4 of the training set's chain (seed 7000)."""
    pytest.importorskip("mujoco")
    home = tmp_path_factory.mktemp("lerobot")
    env = {**os.environ, "HF_LEROBOT_HOME": str(home), "MUJOCO_GL": os.environ.get("MUJOCO_GL", "egl"), "PYTHONPATH": str(VLA)}
    r = subprocess.run([sys.executable, "-m", "chess.sim.collect", "demo4", "--n", "4", "--seed", "7000",
                        "--style", "reach", "--workers", "4"], cwd=VLA, env=env, capture_output=True, text=True)
    assert r.returncode == 0, "chess.sim.collect failed (rc %d), stderr tail:\n%s" % (r.returncode, r.stderr[-3000:])
    return home / "local" / "demo4"


def test_auto_marks_match_the_simulators_ground_truth(sim_demos):
    import prepare_demos as P
    import pyarrow.parquet as pq
    from chess.real import segments

    tasks = P.episode_tasks(sim_demos)
    t = pq.read_table(P._shards(sim_demos)[0])
    eps = t.column("episode_index").to_numpy()
    st, ac = P._stack(t, "observation.state"), P._stack(t, "action")
    for e in range(4):
        src, dst = P.TASK.fullmatch(tasks[e]).groups()
        auto = P.auto_marks(st[eps == e], ac[eps == e], src, dst)
        truth = {segments.name_of(c): f for f, c in segments.marks(sim_demos, e)}
        assert auto is not None, tasks[e]
        for k in P.STAGES:
            assert abs(auto[k] - truth[k]) <= 25, (tasks[e], k, auto[k], truth[k])   # <= 0.8 s at 30 fps


def test_full_preparation_of_a_recording(sim_demos, tmp_path):
    """Pretend the demos were recorded with a different arm calibration, then prepare them like ours."""
    import prepare_demos as P
    import pyarrow.parquet as pq
    from chess.real import segments
    from joint_bridge import JointBridge

    root = tmp_path / "rec"
    shutil.copytree(sim_demos, root)
    kripner = {k: v for k, v in json.loads((VLA / "arm" / "so101_follower_calib.json").read_text()).items()
               if not k.startswith("_")}
    ours = {m: dict(c) for m, c in kripner.items()}
    ours["shoulder_pan"]["range_min"] += 90
    ours["shoulder_pan"]["range_max"] += 90
    to_ours = JointBridge(kripner, ours)                      # write the recording in "our" units ...
    truth_state = P._stack(pq.read_table(P._shards(root)[0]), "observation.state")
    P.convert_joints(root, to_ours)
    (root / "meta" / "chess_bot.json").unlink()
    recorded = P._stack(pq.read_table(P._shards(root)[0]), "observation.state")
    assert np.allclose(recorded[:, 0], truth_state[:, 0] - 90 * 360 / 4095, atol=1e-3)

    P.convert_joints(root, JointBridge(ours, kripner))       # ... and prepare: back in Kripner's units
    P.convert_joints(root, JointBridge(ours, kripner))       # a second run must not convert twice
    back = P._stack(pq.read_table(P._shards(root)[0]), "observation.state")
    assert np.allclose(back, truth_state, atol=1e-3)

    P.recompute_stats(root)
    stats = json.loads((root / "meta" / "stats.json").read_text())
    assert np.allclose(stats["observation.state"]["mean"], truth_state.mean(0), atol=1e-3)
    assert set(stats["action"]) >= {"mean", "std", "min", "max", "q01", "q99", "count"}

    # strip the simulator's marks, then mark again from the joints alone
    import pyarrow as pa
    from lerobot.datasets.io_utils import write_table_one_row_group_per_episode
    for shard in P._shards(root):
        t = pq.read_table(shard)
        t = t.set_column(t.column_names.index("language_persistent"), "language_persistent",
                         pa.array([None] * len(t), type=t.schema.field("language_persistent").type))
        write_table_one_row_group_per_episode(t, Path(shard))
    assert segments.marks(root, 0) == []
    P.mark_all(root, fps=30.0)
    for e in range(4):
        assert [segments.name_of(c) for _, c in segments.marks(root, e)] == list(P.STAGES)
        assert segments.validate(root, e) == []
