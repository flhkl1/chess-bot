"""The generated long-arm model (src/robot/arms/make_arm.py output, PLA-mass patched) must be safe to build from several processes at once, and built only once.
Found by PR #434: test_tmp_leak failed with an XML parse error in the parallel render workers. arm_xml() looked for a file name the generator never writes, so EVERY call
re-ran make_arm.py and rewrote the files in place while other processes (the render workers) were reading them.
Run from ik_chess/: python -m pytest tests/test_arm_cache_race.py -q"""
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CODE = ("import sys; sys.path.insert(0, %r); import mujoco; from ik_chess.scene import arm_xml; "
        "m = mujoco.MjModel.from_xml_path(str(arm_xml('long'))); print('OK', m.nbody)") % str(ROOT)


def _env(tmp):
    return {**os.environ, "TMPDIR": str(tmp), "PYTHONPATH": "", "MUJOCO_GL": "egl"}


def test_concurrent_cold_builds_all_load_the_model(tmp_path):
    procs = [subprocess.Popen([sys.executable, "-c", CODE], env=_env(tmp_path), stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) for _ in range(4)]
    outs = [p.communicate(timeout=300) for p in procs]
    for p, (o, e) in zip(procs, outs):
        assert p.returncode == 0 and o.strip().splitlines()[-1].startswith("OK"), e[-1500:]
    cache = tmp_path / "ik_chess_meshes"
    assert not [d for d in cache.iterdir() if ".tmp" in d.name], "a private build directory was left behind"


def test_the_generated_model_is_built_once_and_reused(tmp_path):
    code = CODE + "; import glob, os; print(sorted((f, os.stat(f).st_mtime_ns) for f in glob.glob(os.environ['TMPDIR'] + '/ik_chess_meshes/arm_ext_*/*.xml')))"
    first = subprocess.run([sys.executable, "-c", code], env=_env(tmp_path), capture_output=True, text=True, timeout=300)
    second = subprocess.run([sys.executable, "-c", code], env=_env(tmp_path), capture_output=True, text=True, timeout=300)
    assert first.returncode == 0 and second.returncode == 0, (first.stderr + second.stderr)[-1500:]
    assert first.stdout.splitlines()[-1] == second.stdout.splitlines()[-1], "the second call rewrote the generated model files"


def test_a_stale_cache_directory_without_the_base_model_is_completed(tmp_path):
    """PR #610 (2026-12-11): a /tmp cleaner had removed the base .xml / .urdf of a cached model and kept its recently read *_pla.xml. arm_xml() regenerated, the
    publishing rename failed (the directory was not empty), the fresh build was discarded, and every later build failed with IndexError until /tmp was cleared."""
    first = subprocess.run([sys.executable, "-c", CODE], env=_env(tmp_path), capture_output=True, text=True, timeout=300)
    assert first.returncode == 0, first.stderr[-1500:]
    (d,) = [d for d in (tmp_path / "ik_chess_meshes").iterdir() if d.name.startswith("arm_ext_")]
    for f in d.iterdir():
        if "_pla" not in f.name:
            f.unlink() if f.is_file() else None
    assert [f.name for f in d.glob("*.xml")] and all("_pla" in f.name for f in d.glob("*.xml"))
    again = subprocess.run([sys.executable, "-c", CODE], env=_env(tmp_path), capture_output=True, text=True, timeout=300)
    assert again.returncode == 0 and again.stdout.strip().splitlines()[-1].startswith("OK"), again.stderr[-1500:]
    assert [f for f in d.glob("*.xml") if "_pla" not in f.name], "the base model was not restored"

