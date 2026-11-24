"""CLI drivers of the real-rig capture mode: `capture coverage` (plan the fixed wrist coverage set for THIS rig's twin) and `capture run` (the capture loop through the runner's Session).
`run` is a DRY run unless `--real --i-am-at-the-robot` is given; --real builds the Session through real.cli.build with the same --execute path as every other verb (confirmation, driver,
cameras, recorder) and is NOT exercised by this repo's tests (stub only)."""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from . import capture as C
from .rig import Rig

ROOT = Path(__file__).resolve().parents[3]


def _read_rgb(p):
    import cv2
    im = cv2.imread(str(p))
    if im is None:
        raise FileNotFoundError(p)
    return cv2.cvtColor(im, cv2.COLOR_BGR2RGB)


def replay_rig(frames_dir=None):
    """ReplayCameras for a dry run: <dir>/overhead.jpg, diagonal.jpg, wrist.jpg, default calib/empty_ref and the first hand-eye wrist frame (real images, real code path)."""
    from real.cameras import ReplayCamera
    d = Path(frames_dir) if frames_dir else None
    paths = dict(overhead=(d / "overhead.jpg") if d else ROOT / "calib/empty_ref/overhead.jpg", diagonal=(d / "diagonal.jpg") if d else ROOT / "calib/empty_ref/diagonal.jpg",
                 wrist=(d / "wrist.jpg") if d else ROOT / "calib/wrist_handeye_auto/view_00.png")
    return {k: ReplayCamera([_read_rgb(p)]) for k, p in paths.items()}


def build_session(args, rig: Rig):
    from real.session import DRY, Session
    if getattr(args, "real", False):
        if not getattr(args, "i_am_at_the_robot", False):
            sys.exit("--real needs --i-am-at-the-robot (the operator is at the arm with a hand on the power switch)")
        from real import cli as rcli
        ns = SimpleNamespace(config=args.config, board_model=None, robot_color=None, slow=True, execute=True, hover=False, port=None, record=getattr(args, "record", None),
                             no_cameras=False, cameras_only=False, no_recogniser=True, allow_nominal_board=False)
        return rcli.build(ns, need_arm=True), True
    return Session(rig.cfg, rig.bm, DRY, True, rig=replay_rig(getattr(args, "frames", None))), False


def cmd_coverage(args):
    from .twin_session import usable_library
    from .housing_check import build_variant
    from .probe_planner import Library
    from .transit import TransitPlanner
    rig = Rig.load(args.config)
    tw = build_variant(rig, args.variant)
    lib = usable_library(tw, Library.load(args.lib), max_size=2000, per_square=16)
    cov = C.coverage_set(rig, lib, tw.mo.ready_pose()[:5], leg=TransitPlanner(tw).leg)
    cov.save(args.out)
    print("coverage ->", args.out)


def cmd_run(args):
    from .real_io import RealCaptureIO
    rig = Rig.load(args.config)
    s, real = build_session(args, rig)
    cov = C.Coverage.load(args.coverage)
    io = RealCaptureIO(s, rig, allow_motion=real)
    cal = C.calib_version(rig)
    sess = C.Session(Path(args.out) / "sessions", time.strftime("%Y%m%d_%H%M") + ("" if real else "_dry"), set_name=args.set, lamp=args.lamp, lux=args.lux, lamp_every=args.lamp_every)
    for k in range(args.boards):
        if sess.lighting_due() and not args.no_prompt:
            input("CHANGE THE LAMP SETUP now (different lamp / position / brightness), then press Enter: ")
            sess = C.Session(sess.root, time.strftime("%Y%m%d_%H%M") + ("" if real else "_dry"), set_name=sess.set_name, lamp=sess.lamp, lux=sess.lux, lamp_every=sess.lamp_every)
        if not args.no_prompt:
            input(f"Board {k + 1}/{args.boards}: scramble the board by hand (16-32 pieces, illegal welcome), hands clear, then press Enter: ")
        C.capture_board(io, rig, cov, sess, cal)
    print(json.dumps(dict(dry=io.dry, plans_validated=len(io.validated), validated=io.validated[:3]), indent=1))
    s.close() if hasattr(s, "close") else None
