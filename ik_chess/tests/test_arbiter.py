"""Arbiter tests: synthetic event logs (compliant and violating) + the committed AlphaZero demo trace.
Run: python -m pytest ik_chess/tests/test_arbiter.py -q   (from ik_chess/)"""
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import arbiter as A  # noqa: E402

W = dict(white=True, arm=1)


def ev(t, frame, piece=None, sq=None, arm=1, text=""):
    return dict(type=t, frame=frame, arm=arm, piece=piece, sq=sq, text=text)


def rules(meta, events):
    return {v.rule for v in A.check_ply(meta, events) if v.severity == "violation"}


def castle_meta():
    return A.PlyMeta(1, kind="castle", mover="w_K_0", rook="w_R_1", to_sq="g1", **W)


def castle_ok():
    return [ev("grasp", 10, "w_K_0", "e1"), ev("release", 20, "w_K_0", "g1"), ev("grasp", 30, "w_R_1", "h1"),
            ev("release", 40, "w_R_1", "f1"), ev("press", 50, sq="button:w")]


def test_castle_king_first_passes():
    assert rules(castle_meta(), castle_ok()) == set()


def test_castle_rook_first_fails():
    e = [ev("grasp", 10, "w_R_1", "h1"), ev("release", 20, "w_R_1", "f1"), ev("grasp", 30, "w_K_0", "e1"),
         ev("release", 40, "w_K_0", "g1"), ev("press", 50, sq="button:w")]
    assert "CASTLE_ORDER" in rules(castle_meta(), e)


def test_castle_rook_grasped_while_king_still_held_fails():
    e = [ev("grasp", 10, "w_K_0", "e1"), ev("grasp", 12, "w_R_1", "h1"), ev("release", 20, "w_K_0", "g1"),
         ev("release", 40, "w_R_1", "f1"), ev("press", 50, sq="button:w")]
    assert "CASTLE_ORDER" in rules(castle_meta(), e)


def test_castle_adjust_between_king_and_rook_fails():
    e = castle_ok()
    e += [ev("announce", 22, "w_K_0", "g1"), ev("adjust", 23, "w_K_0", "g1")]
    assert "CASTLE_ADJUST" in rules(castle_meta(), e)


def test_castle_incomplete_fails():
    e = castle_ok()[:2] + [ev("press", 50, sq="button:w")]
    assert "MOVE_INCOMPLETE" in rules(castle_meta(), e)


def normal_meta():
    return A.PlyMeta(1, kind="normal", mover="w_N_1", to_sq="f3", **W)


def normal_ok():
    return [ev("grasp", 10, "w_N_1", "g1"), ev("release", 20, "w_N_1", "f3"), ev("press", 30, sq="button:w")]


def test_normal_passes():
    assert rules(normal_meta(), normal_ok()) == set()


def test_untouched_piece_grasp_fails():
    e = normal_ok() + [ev("grasp", 5, "w_P_5", "f2")]
    assert "UNTOUCHED_CONTACT" in rules(normal_meta(), e)


def test_other_arm_handling_fails():
    e = [ev("grasp", 10, "w_N_1", "g1", arm=0), ev("release", 20, "w_N_1", "f3", arm=0), ev("press", 30, sq="button:w")]
    assert "TWO_HANDS" in rules(normal_meta(), e)


def test_no_press_fails():
    assert "NO_PRESS" in rules(normal_meta(), normal_ok()[:2])


def test_press_before_release_fails():
    e = [ev("grasp", 10, "w_N_1", "g1"), ev("press", 15, sq="button:w"), ev("release", 20, "w_N_1", "f3")]
    assert "PRESS_BEFORE_RELEASE" in rules(normal_meta(), e)


def test_press_by_other_arm_fails():
    e = normal_ok()[:2] + [ev("press", 30, sq="button:w", arm=0)]
    assert "PRESS_WRONG_HAND" in rules(normal_meta(), e)


def test_press_opponent_button_fails():
    e = normal_ok()[:2] + [ev("press", 30, sq="button:b")]
    assert "PRESS_WRONG_BUTTON" in rules(normal_meta(), e)


def test_double_press_fails():
    assert "MULTI_PRESS" in rules(normal_meta(), normal_ok() + [ev("press", 35, sq="button:w")])


def test_announced_adjust_passes():
    e = normal_ok()[:2] + [ev("announce", 22, "w_N_1", "f3", text="j'adoube f3"), ev("adjust", 23, "w_N_1", "f3"),
                           ev("grasp", 24, "w_N_1", "f3"), ev("release", 28, "w_N_1", "f3"), ev("press", 30, sq="button:w")]
    assert rules(normal_meta(), e) == set()


def test_unannounced_adjust_fails():
    e = normal_ok()[:2] + [ev("adjust", 23, "w_N_1", "f3"), ev("press", 30, sq="button:w")]
    assert "ADJUST_NO_ANNOUNCE" in rules(normal_meta(), e)


def test_announce_after_adjust_fails():
    e = normal_ok()[:2] + [ev("adjust", 23, "w_N_1", "f3"), ev("announce", 24, "w_N_1", "f3"), ev("press", 30, sq="button:w")]
    assert "ADJUST_NO_ANNOUNCE" in rules(normal_meta(), e)


def test_adjust_in_opponents_turn_fails():
    e = normal_ok() + [ev("announce", 5, "b_P_4", "e5", arm=0), ev("adjust", 6, "b_P_4", "e5", arm=0)]
    assert "ADJUST_NOT_OWN_TURN" in rules(normal_meta(), e)


def test_adjust_after_press_fails():
    e = normal_ok() + [ev("announce", 31, "w_N_1", "f3"), ev("adjust", 32, "w_N_1", "f3")]
    assert "ADJUST_AFTER_PRESS" in rules(normal_meta(), e)


def cap_meta(kind="capture"):
    return A.PlyMeta(1, kind=kind, mover="w_N_1", victim="b_P_3", to_sq="f3", **W)


def test_capture_victim_first_passes():
    e = [ev("grasp", 5, "b_P_3", "f3"), ev("release", 9, "b_P_3", "tray:1:2"), ev("grasp", 10, "w_N_1", "g1"),
         ev("release", 20, "w_N_1", "f3"), ev("press", 30, sq="button:w")]
    assert rules(cap_meta(), e) == set()


def test_capture_mover_released_before_victim_removed_fails():
    e = [ev("grasp", 10, "w_N_1", "g1"), ev("release", 20, "w_N_1", "f3"), ev("grasp", 22, "b_P_3", "f3"),
         ev("release", 26, "b_P_3", "tray:1:2"), ev("press", 30, sq="button:w")]
    assert "CAPTURE_ORDER" in rules(cap_meta(), e)


def test_capture_victim_not_removed_fails():
    e = [ev("grasp", 10, "w_N_1", "g1"), ev("release", 20, "w_N_1", "f3"), ev("press", 30, sq="button:w")]
    assert "MOVE_INCOMPLETE" in rules(cap_meta(), e)


def test_en_passant_victim_removed_passes():
    m = A.PlyMeta(1, kind="en_passant", mover="w_P_4", victim="b_P_3", to_sq="d6", **W)
    e = [ev("grasp", 5, "b_P_3", "d5"), ev("release", 9, "b_P_3", "tray:1:0"), ev("grasp", 10, "w_P_4", "e5"),
         ev("release", 20, "w_P_4", "d6"), ev("press", 30, sq="button:w")]
    assert rules(m, e) == set()


def promo_meta(p):
    return A.PlyMeta(1, kind="promo_normal", mover="w_P_0", promo=p, to_sq="a8", allowed_extra=("w_Q_1", "w_N_1"), **W)


def promo_events(piece):
    return [ev("grasp", 5, "w_P_0", "a7"), ev("release", 9, "w_P_0", "tray:1:0"), ev("grasp", 10, piece, "tray:1:1"),
            ev("release", 20, piece, "a8"), ev("press", 30, sq="button:w")]


def test_promotion_to_queen_passes():
    assert rules(promo_meta("Q"), promo_events("w_Q_1")) == set()


def test_underpromotion_played_as_queen_fails():
    assert "PROMO_WRONG_PIECE" in rules(promo_meta("N"), promo_events("w_Q_1"))


def test_underpromotion_with_right_piece_passes():
    assert rules(promo_meta("N"), promo_events("w_N_1")) == set()


# ---- clock hover (physical layer, synthetic frames) --------------------------------------------------------------
def _L():
    return SimpleNamespace(clock_center=(0.4, 0.4), clock_half_extents=lambda: (0.02, 0.05), button_top=0.045, button_travel=0.006)


def _frames(tcp, depth):
    n = len(tcp)
    return A.Frames(depth=np.array(depth, np.float32).reshape(n, 2), tcp=np.array(tcp, np.float32).reshape(n, 1, 3))


def test_hover_over_clock_without_press_fails():
    F = _frames([[0.4, 0.4, 0.07]] * 20, [[0, 0]] * 20)           # 25 mm above the button for 20 frames
    v = A.check_hover(F, _L(), 0.08, lambda f: 1)
    assert [x.rule for x in v] == ["CLOCK_HOVER"]


def test_press_visit_passes_and_parked_elsewhere_passes():
    tcp = [[0.4, 0.4, 0.05]] * 5 + [[0.4, 0.4, 0.045]] * 3 + [[0.4, 0.4, 0.2], [0.0, 0.2, 0.5]] + [[0.0, 0.2, 0.5]] * 30
    dep = [[0, 0]] * 5 + [[0.006, 0]] * 3 + [[0, 0]] * 32
    assert A.check_hover(_frames(tcp, dep), _L(), 0.08, lambda f: 1) == []


def test_resting_on_clock_after_press_warns():
    tcp = [[0.4, 0.4, 0.045]] * 30
    dep = [[0.006, 0]] * 2 + [[0, 0]] * 28
    v = A.check_hover(_frames(tcp, dep), _L(), 0.08, lambda f: 1)
    assert v and v[0].severity == "warning"


# ---- log-only audit ----------------------------------------------------------------------------------------------
def test_log_timeline_press_order():
    ok = dict(ply=1, kind="normal", ok=True, timeline=[("pick_start", 0), ("grasped", 3), ("released", 5), ("pressed", 8), ("home", 9)])
    bad = dict(ply=2, kind="normal", ok=True, timeline=[("pick_start", 0), ("grasped", 3), ("pressed", 4), ("released", 5), ("home", 9)])
    nop = dict(ply=3, kind="normal", ok=True, timeline=[("pick_start", 0), ("released", 5), ("home", 9)])
    assert A.audit_log([ok]) == []
    assert [v.rule for v in A.audit_log([bad])] == ["PRESS_BEFORE_RELEASE"]
    assert [v.rule for v in A.audit_log([nop])] == ["NO_PRESS"]


def test_log_castle_without_identity_is_unverifiable_warning():
    r = dict(ply=1, kind="castle", ok=True, timeline=[("released", 5), ("pressed", 8)])
    v = A.audit_log([r])
    assert v and v[0].severity == "warning" and v[0].rule == "CASTLE_ORDER"


# ---- the committed AlphaZero demo trace (8 ordinary plies) --------------------------------------------------------
DEMO = Path(__file__).resolve().parents[1] / "demos" / "alphazero_stockfish8.trace.npz"


@pytest.mark.skipif(not DEMO.exists(), reason="demo trace not present")
def test_alphazero_partial_trace_is_clean():
    V, info = A.audit_trace(str(DEMO))
    assert info["plies"] == 8 and info["presses"] == 8
    assert [v for v in V if v.severity == "violation"] == []


def test_displaced_without_announce_fails_and_with_announce_passes():
    e = normal_ok() + [ev("displaced", 12, "w_P_5", "f2")]
    assert "DISPLACED_UNANNOUNCED" in rules(normal_meta(), e)
    e2 = e + [ev("announce", 13, "w_P_5", "f2", text="piece displaced")]
    assert "DISPLACED_UNANNOUNCED" not in rules(normal_meta(), e2)


# ---- illegal move of the opponent: the robot waits, the head shake touches nothing --------------------------------------
def _F(contacts):
    n = len(contacts)
    return A.Frames(contacts=[set(c) for c in contacts], btn=[set() for _ in range(n)], depth=np.zeros((n, 2), np.float32),
                    tcp=np.zeros((n, 2, 3), np.float32))


def test_wait_then_correction_without_contact_passes():
    evs = [ev("illegal_move", 10, text="7.5.1", arm=1), ev("gesture_start", 11), ev("gesture_end", 20), ev("correction_accepted", 40)]
    assert A.check_illegal_windows(evs, _F([[]] * 60)) == []


def test_robot_move_before_correction_fails():
    evs = [ev("illegal_move", 10), ev("grasp", 25, "w_P_4", "e2"), ev("correction_accepted", 40)]
    assert [v.rule for v in A.check_illegal_windows(evs, _F([[]] * 60))] == ["ILLEGAL_MOVE_ACT"]


def test_contact_while_waiting_fails_and_gesture_touch_flagged():
    evs = [ev("illegal_move", 10), ev("gesture_start", 11), ev("gesture_end", 20), ev("correction_accepted", 40)]
    fr = [[]] * 60
    fr[15] = [(1, "w_P_4")]
    rs = {v.rule for v in A.check_illegal_windows(evs, _F(fr))}
    assert rs == {"ILLEGAL_MOVE_ACT", "GESTURE_TOUCH"}


def test_contact_after_correction_is_not_a_wait_violation():
    evs = [ev("illegal_move", 10), ev("correction_accepted", 20)]
    fr = [[]] * 60
    fr[30] = [(1, "w_P_4")]
    assert A.check_illegal_windows(evs, _F(fr)) == []


# ---- TELEPORT (issue #88): pose jumps with no contact = simulator state restore -------------------------------------------
NAMES = ["w_P_0", "w_P_1", "b_P_0"]


def _TF(n, rot_deg=None, contacts=None):
    F = A.Frames(names=NAMES, contacts=[set(c) for c in (contacts or [[]] * n)], btn=[set() for _ in range(n)], pp=[set() for _ in range(n)],
                 depth=np.zeros((n, 2), np.float32), tcp=np.zeros((n, 2, 3), np.float32), up=np.ones((n, 3), np.float32),
                 pos=np.zeros((n, 3, 3), np.float32) + np.array([[0, 0, 0], [0.1, 0, 0], [0.2, 0, 0]], np.float32),
                 rot=np.tile(np.eye(3, dtype=np.float32).reshape(1, 1, 9), (n, 3, 1)), armq=np.zeros((n, 2, 6), np.float32))
    return F


def test_still_scene_has_no_teleport():
    assert A.check_teleport(_TF(30)) == []


def test_single_piece_jump_without_contact_is_teleport():
    F = _TF(30)
    F.pos[15:, 0, 0] += 0.005                      # 5 mm jump, nobody touched it
    v = A.check_teleport(F)
    assert [x.rule for x in v] == ["TELEPORT"] and v[0].frame == 15


def test_state_restore_several_pieces_together():
    F = _TF(30)
    F.pos[15:, 0, 1] += 0.02
    F.pos[15:, 1, 1] -= 0.03
    v = A.check_teleport(F)
    assert len(v) == 1 and "state-restore signature" in v[0].msg


def test_jump_while_gripper_holds_piece_is_physics():
    F = _TF(30, contacts=[[]] * 10 + [[(1, "w_P_0")]] * 20)
    F.pos[15:, 0, 0] += 0.03                       # carried: arm contact in the window
    assert A.check_teleport(F) == []


def test_settling_just_after_release_is_ok_but_late_jump_is_not():
    F = _TF(60, contacts=[[(1, "w_P_0")]] * 10 + [[]] * 50)
    F.pos[12:, 0, 2] -= 0.003                      # drops 3 mm two frames after release
    assert A.check_teleport(F) == []
    F.pos[40:, 0, 2] += 0.003                      # 30 frames later, no contact: not physics
    assert [x.rule for x in A.check_teleport(F)] == ["TELEPORT"]


def test_rotation_jump_over_2_degrees_without_contact():
    F = _TF(30)
    c, s_ = np.cos(np.radians(5)), np.sin(np.radians(5))
    F.rot[15:, 1] = np.array([c, -s_, 0, s_, c, 0, 0, 0, 1], np.float32)
    assert [x.rule for x in A.check_teleport(F)] == ["TELEPORT"]


def test_arm_joint_jump_is_teleport_but_normal_motion_is_not():
    F = _TF(30)
    F.armq[:, 0, 0] = np.linspace(0, 0.18 * 29, 30)          # fastest real motion
    assert A.check_teleport(F) == []
    F.armq[15:, 0, 0] += 1.0
    assert [x.rule for x in A.check_teleport(F)] == ["TELEPORT"]


def test_knocked_neighbour_chain_is_caused():
    F = _TF(30, contacts=[[]] * 10 + [[(1, "w_P_0")]] * 20)
    F.pos[15:, 0, 0] += 0.01
    F.pos[15:, 1, 0] += 0.01                       # w_P_1 pushed by w_P_0
    for g in (14, 15):
        F.pp[g] = {frozenset(("w_P_0", "w_P_1"))}
    assert A.check_teleport(F) == []


def test_legacy_log_retry_counts_as_restore_and_state_restores_zero_is_clean():
    row = dict(ply=1, kind="normal", ok=True, retries_used=1, timeline=[("released", 5), ("pressed", 8)])
    assert [v.rule for v in A.audit_log([row])] == ["TELEPORT"]
    assert A.audit_log([dict(row, state_restores=0)]) == []
    assert A.audit_log([dict(row, retries_used=0)]) == []
