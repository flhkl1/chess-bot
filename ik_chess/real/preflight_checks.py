"""Read-only checks that come BEFORE any motion (smoke-test stages 1 and 2). Nothing here writes to a servo, opens a torque
switch or sends a goal; the arm's state is left exactly as found.

  hardware_check(bus, cfg)     servo Status / Torque_Limit / temperature / voltage / torque-enable, read from the bus
  calibration_files(cfg)       the calibration files the runner needs exist
  describe_read(board, seen, reader)   a read of the overhead camera, shown against an expected position
Each returns (problems, lines): problems non-empty = FAIL (stop)."""
from __future__ import annotations

from pathlib import Path

import chess

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
TEMP_FAIL_C = 60            # STS3215 shuts down about 70 C; stop well before
VOLT_RANGE = (10.5, 13.0)   # V, a 12 V supply


def hardware_check(bus, cfg):
    """`bus`: an opened lerobot motors bus (only `sync_read` is called on it)."""
    def rd(reg):
        return {m: int(v) for m, v in bus.sync_read(reg, normalize=False, num_retry=3).items()}
    problems, lines = [], []
    status, tl, te = rd("Status"), rd("Torque_Limit"), rd("Torque_Enable")
    temp, volt, load, pos = rd("Present_Temperature"), rd("Present_Voltage"), rd("Present_Load"), rd("Present_Position")
    exp = cfg.torque_limit_expected or {}
    for j in JOINTS:
        if j not in status:
            problems.append(f"{j}: no reply from the servo")
            continue
        row = f"  {j:14s} status {status[j]:#04x}  torque_limit {tl[j]:4d}  torque {'ON ' if te[j] else 'off'}  {temp[j]:3d} C  {volt[j] / 10:4.1f} V  load {load[j] / 10:+5.1f} %  raw pos {pos[j]}"
        lines.append(row)
        if status[j]:
            problems.append(f"{j}: Status {status[j]:#x} (an error flag is set: overload / overheat / voltage; power-cycle and look)")
        if j in exp and tl[j] != exp[j]:
            problems.append(f"{j}: Torque_Limit {tl[j]} is not the configured {exp[j]} (protection tripped and latched?)")
        if temp[j] >= TEMP_FAIL_C:
            problems.append(f"{j}: {temp[j]} C (>= {TEMP_FAIL_C}): let it cool")
        if not VOLT_RANGE[0] <= volt[j] / 10 <= VOLT_RANGE[1]:
            problems.append(f"{j}: supply {volt[j] / 10:.1f} V outside {VOLT_RANGE[0]}-{VOLT_RANGE[1]} V")
    on = [j for j in JOINTS if te.get(j)]
    lines.append(f"  torque is ON on {len(on)}/{len(JOINTS)} joints" + ("" if len(on) in (0, len(JOINTS)) else "  (MIXED: some joints limp, some holding: look at the arm before anything else)"))
    if len(on) not in (0, len(JOINTS)):
        problems.append("torque is on for only some joints")
    return problems, lines


def calibration_files(cfg):
    from .vision_remote import WEIGHTS                    # the same path as yolo_pieces.WEIGHTS, without importing the YOLO stack
    need = {"board model": cfg.board_model, "overhead extrinsics": cfg.extrinsics_overhead, "wrist hand-eye": cfg.hand_eye,
            "joint residual": cfg.joint_residual, "overhead intrinsics": str(Path(cfg.intrinsics_dir) / "camera_intrinsics_overhead.json"),
            "wrist intrinsics": str(Path(cfg.intrinsics_dir) / "camera_intrinsics_wrist.json")}
    remote = getattr(cfg, "vision_remote", None)
    if not remote:
        need["YOLO weights"] = str(WEIGHTS)              # with vision_remote the weights live on the vision server instead (#431)
    pp = (cfg.setup or {}).get("piece_profiles")
    if pp:
        need["piece profiles"] = pp
    problems, lines = [], []
    if remote:
        from .vision_remote import health
        ok, why = health(remote)
        lines.append(f"  {'ok     ' if ok else 'MISSING'} vision server: {remote}{'' if ok else ' (' + why + ')'}")
        if not ok:
            problems.append(f"vision server {remote} not reachable: {why}")
    for k, p in need.items():
        ok = Path(p).exists()
        lines.append(f"  {'ok     ' if ok else 'MISSING'} {k}: {p}")
        if not ok:
            problems.append(f"{k} not found: {p}")
    if (cfg.setup or {}).get("wrist_housing") and not Path(cfg.hand_eye).exists():
        problems.append("setup.wrist_housing is set but the hand-eye file is missing: the twin would plan WITHOUT the housing")
    return problems, lines


def describe_read(board: chess.Board, seen: dict, reader):
    """-> (problems, lines): the read as an 8x8 picture (W / B = a white / black piece seen, . = none) next to the expected position (P = expected piece, . none), and every disagreement."""
    from .play import compare, real
    lines = ["  read (W/B/.)        expected (w/b/.)"]
    for r in range(7, -1, -1):
        got = " ".join(("W" if reader.white(seen[chess.square_name(chess.square(f, r))]) else "B") if chess.square_name(chess.square(f, r)) in seen else "." for f in range(8))
        exp = " ".join(("." if board.piece_at(chess.square(f, r)) is None else ("w" if board.piece_at(chess.square(f, r)).color else "b")) for f in range(8))
        lines.append(f"  {r + 1}  {got}      {exp}")
    lines.append("     a b c d e f g h")
    mm = real(compare(board, seen, reader))
    lines.append(f"  {len(seen)} pieces seen, {len(mm)} disagreement(s) with the expected position, colour threshold {reader.thr:.0f}")
    return [f"{sq}: {what}" for sq, what, _ in mm], lines
