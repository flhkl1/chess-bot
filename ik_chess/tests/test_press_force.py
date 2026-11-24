"""The clock press must load only the BUTTON (#237). `Skills.press` checked the button depth only after each whole column segment, so the gripper kept descending: at IK_NOSLIP=5 it ended 7 mm below the clock top, 20 mm into a button with 6 mm of travel,
pushing the (static) clock body at about 41 N and tripping the tracking monitor on e7e5; at IK_NOSLIP=0 it already touched the body at about 2 N. On the real robot that would slide or tip the DGT clock.
During every press (kind == 'press') of the determinism game (extended arm, 40 mm squares, seed 5, e2e4 then e7e5, both buttons): contact force on `clock_body` stays under 1 N and the button never goes more than 25 % past its travel.
One world per setting (about 1 GB): run through dibs."""
import sys
from pathlib import Path

import chess
import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest.cases import Case  # noqa: E402
from simtest.runner import build  # noqa: E402


@pytest.mark.parametrize("noslip", [0, 5])
def test_press_loads_only_the_button(noslip, monkeypatch):
    monkeypatch.setenv("IK_NOSLIP", str(noslip))
    w, mo, pl, b = build(Case(seed=5, arm="extended", square=0.040))
    L = w.L
    arm_g = set(int(g) for g in mo.cl.arm_g)
    worst = dict(body=0.0, depth=0.0)
    f6 = np.zeros(6)

    def hook(srv):
        if getattr(mo, "_kind", None) != "press":
            return
        for who in "wb":
            worst["depth"] = max(worst["depth"], w.button_depth(who))
        for i in range(w.d.ncon):
            c = w.d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            if (g1 in arm_g) != (g2 in arm_g):
                other = g2 if g1 in arm_g else g1
                if w.m.geom(other).name == "clock_body":
                    mujoco.mj_contactForce(w.m, w.d, i, f6)
                    worst["body"] += 0.0
                    worst["body"] = max(worst["body"], abs(float(f6[0])))
    w.clock.hooks.append(hook)
    for uci in ("e2e4", "e7e5"):
        mv = chess.Move.from_uci(uci)
        r = pl.play(b, mv)
        assert r.ok, f"{uci} failed at IK_NOSLIP={noslip}: {r.phase}: {r.why}"
        b.push(mv)
    assert worst["body"] < 1.0, f"IK_NOSLIP={noslip}: the press pushed the clock body at {worst['body']:.1f} N (only the button may be loaded)"
    assert worst["depth"] <= 1.25 * L.button_travel, f"IK_NOSLIP={noslip}: the button went {1000 * worst['depth']:.1f} mm deep (travel {1000 * L.button_travel:.1f} mm)"
