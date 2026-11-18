import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "policy"))
import gpu_presets as G  # noqa: E402


@pytest.mark.parametrize("name,mem,key", [
    ("NVIDIA A100-SXM4-80GB", 81920, "A100-80G"), ("NVIDIA A100-SXM4-40GB", 40960, "A100-40G"),
    ("NVIDIA L4", 23034, "L4-24G"), ("Tesla T4", 15360, "T4-16G"), ("NVIDIA H100 80GB HBM3", 81559, "A100-80G"),
    ("NVIDIA RTX PRO 6000 Blackwell Server Edition", 97887, "A100-80G")])
def test_key(name, mem, key):
    assert G.key_for(name, mem) == key


def test_effective_batch_same_everywhere():
    for k, p in G.PRESETS.items():
        assert p["batch"] * p["accum"] == G.EFFECTIVE_BATCH, k


def test_select_and_precision():
    assert G.select("NVIDIA A100-SXM4-40GB", 40960)["dtype"] == "bfloat16"
    l4 = G.select("NVIDIA L4", 23034)
    assert l4["dtype"] == "bfloat16" and l4["batch"] < G.select("NVIDIA A100-SXM4-40GB", 40960)["batch"] and l4["effective_batch"] == 32


def test_t4_refused_unless_forced():
    with pytest.raises(RuntimeError, match="cannot train"):
        G.select("Tesla T4", 15360)
    assert G.select("Tesla T4", 15360, force=True)["dtype"] == "float16"


def test_unknown_and_none():
    with pytest.raises(RuntimeError):
        G.select("Some New GPU", 12000)
    with pytest.raises(RuntimeError):
        G.select("none", 0)


def test_plan_budget():
    a100 = G.select("NVIDIA A100-SXM4-40GB", 40960)
    est = G.plan(a100, 400, budget_units=60)
    assert 0 < est["units"] < 60
    with pytest.raises(RuntimeError, match="compute units"):
        G.plan(a100, 6400, budget_units=60)
    l4 = G.select("NVIDIA L4", 23034)
    assert G.plan(l4, 400, budget_units=60)["hours"] > est["hours"]     # slower GPU, longer wall time
    with pytest.raises(RuntimeError, match="steps <="):
        G.plan(l4, 2000, budget_units=20)


def test_record_run(tmp_path):
    a = G.select("NVIDIA L4", 23034)
    f = G.record_run(tmp_path, {"name": "NVIDIA L4"}, a, G.plan(a, 100, 60), {"s_per_step": 18.7})
    G.record_run(tmp_path, {"name": "NVIDIA L4"}, a, G.plan(a, 100, 60))
    import json
    assert len(json.loads(f.read_text())) == 2


def _cells(nb_name):
    import json
    nb = json.load(open(Path(__file__).resolve().parents[1] / "src" / "policy" / nb_name))
    return ["".join(c["source"]) for c in nb["cells"] if c["cell_type"] == "code"]


def test_notebook_embeds_the_same_module():
    mod = (Path(__file__).resolve().parents[1] / "src" / "policy" / "gpu_presets.py").read_text()
    cell = next(s for s in _cells("train_pi05.ipynb") if s.startswith("%%writefile /content/gpu_presets.py"))
    assert cell.split("\n", 1)[1].rstrip() == mod.rstrip()


@pytest.mark.parametrize("nb_name", ["train_pi05.ipynb", "train_pi05_extended.ipynb"])
@pytest.mark.parametrize("gpu,mem,batch,dtype", [("NVIDIA A100-SXM4-40GB", 40960, 8, "bfloat16"), ("NVIDIA L4", 23034, 2, "bfloat16")])
def test_notebook_preset_cell_runs_with_mocked_gpu(nb_name, gpu, mem, batch, dtype, tmp_path, monkeypatch):
    cell = next(s for s in _cells(nb_name) if "GPU = G.detect()" in s)
    cell = cell.replace('sys.path.insert(0, "/content/chess-bot/src/policy")', "").replace('sys.path.insert(0, "/content")', "")
    monkeypatch.setattr(G, "detect", lambda: {"name": gpu, "mem_mb": mem, "torch_name": gpu})
    ns = {"STEPS": 400, "MAX_HOURS": 7.0, "BUDGET_UNITS": 60, "EVAL_MINUTES": 30, "DRIVE_ROOT": str(tmp_path), "RUN": "r"}
    exec(cell, ns)
    assert ns["BATCH"] == batch and ns["BATCH"] * ns["ACCUM"] == 32 and ns["DTYPE"] == dtype
    assert (tmp_path / "r" / "run_meta.json").exists()
