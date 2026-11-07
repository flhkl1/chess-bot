"""Run Kripner's demo collector on macOS.

His recorder encodes video on LeRobot's streaming (background-thread) encoder. On macOS the SVT-AV1
library inside PyAV aborts when that thread tears an encoder down ("BUG IN CLIENT OF LIBDISPATCH:
Semaphore object deallocated while in use"), killing the run after ~40 episodes. This wrapper turns
streaming encoding off (each episode is encoded after it ends, on the main thread) and otherwise
runs chess.sim.collect unchanged. Linux (Colab) does not need it.

  cd third_party/vla-chess && HF_LEROBOT_HOME=../../data/lerobot MUJOCO_GL=cgl \
      ../../.venv-sim/bin/python ../../src/policy/collect_mac.py king_reach --n 400 --seed 7000 --style reach --workers 8
"""

import runpy
import sys

from lerobot.datasets.lerobot_dataset import LeRobotDataset

_create = LeRobotDataset.create.__func__


def _create_no_streaming(cls, *args, **kwargs):
    kwargs["streaming_encoding"] = False
    kwargs.pop("encoder_queue_maxsize", None)
    return _create(cls, *args, **kwargs)


LeRobotDataset.create = classmethod(_create_no_streaming)
sys.argv[0] = "chess.sim.collect"
runpy.run_module("chess.sim.collect", run_name="__main__", alter_sys=True)
