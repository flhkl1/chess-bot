"""12 V supply budget on paper (2026-12-04): the arm's 12 V 5 A supply (docs/USER_CHECKLIST.md) against 6 arm servos plus the rail servo (STS3215 12 V).
Sources: stall 2.94 N.m at 2.7 A (docs/SIMUL_RAIL.md 3g) -> Kt = 1.09 N.m/A; 'holding the elbow draws about 0.9 A at 0.97 N.m' (docs/ELBOW_OPTIONS.md); joint loads as % of 2.94 N.m from docs/LONG_ARM_JOINT_MARGINS.md
(shoulder lift 38 to 45 percent, elbow 33 to 38 percent at the far poses); overload latch at 80 percent (2.35 N.m); ASSUMED (no measurement): idle 0.05 A per servo, wrist flex 0.45 N.m, pan and wrist roll 0.1 N.m, gripper hold 0.33 N.m.
Rail servo: friction 18 wheels x 40 N x 0.01 = 7.2 N + 3 kg x 1 m/s2 = 3 N at the pulley radius 19.1 mm; homing torque limit 200/1000; normal Torque_Limit 600/1000; Protection_Current 400 x 6.5 mA = 2.6 A (docs/SIMUL_RAIL.md, carriage_driver.py).
python3 supply_budget.py"""
KT = 2.94/2.7; IDLE = 0.05; SUPPLY_A = 5.0
def amps(tau): return IDLE+tau/KT
arm = {"shoulder lift": (1.13, 1.32), "elbow": (0.97, 1.11), "wrist flex": (0.45, 0.45), "shoulder pan": (0.1, 0.1), "wrist roll": (0.1, 0.1), "gripper (holding a piece)": (0.33, 0.33)}
typ = sum(amps(a) for a, b in arm.values()); mx = sum(amps(b) for a, b in arm.values())
latch = amps(0.8*2.94)                      # one joint at the overload latch (80 percent), a bad command
arm_peak = 2*latch+sum(amps(v[0]) for k, v in arm.items() if k not in ("shoulder lift", "elbow"))
rail_move = amps((7.2+3.0)*0.0191); rail_home = amps(0.2*2.94); rail_limit = amps(0.6*2.94); rail_fault = 2.6
if __name__ == "__main__":
    for k, (a, b) in arm.items(): print(f"{k:28s} {a:.2f}-{b:.2f} N.m -> {amps(a):.2f}-{amps(b):.2f} A")
    print(f"arm total, typical working pose {typ:.2f} A ({typ/SUPPLY_A*100:.0f} percent of {SUPPLY_A:.0f} A), far pose {mx:.2f} A ({mx/SUPPLY_A*100:.0f}%)")
    print(f"arm with shoulder AND elbow at the 80 percent latch: {arm_peak:.2f} A (above the supply: {arm_peak/SUPPLY_A*100:.0f}%)")
    print(f"rail servo: moving {rail_move:.2f} A, homing {rail_home:.2f} A (arm stowed), at the 600/1000 torque limit {rail_limit:.2f} A, fault protection {rail_fault} A")
    print(f"typical total (arm {typ:.2f} + rail moving {rail_move:.2f}) = {typ+rail_move:.2f} A = {(typ+rail_move)/SUPPLY_A*100:.0f}% of the 5 A supply")
    print(f"far pose + rail at the torque limit = {mx+rail_limit:.2f} A = {(mx+rail_limit)/SUPPLY_A*100:.0f}%; transient (latch pair + rail moving) = {arm_peak+rail_move:.2f} A = {(arm_peak+rail_move)/SUPPLY_A*100:.0f}%")
    print(f"voltage drop on a 3.5 m 22 AWG bus cable pair (0.053 ohm/m, 2 wires): {2*3.5*0.053*2.7:.2f} V at 2.7 A; on 18 AWG (0.021 ohm/m): {2*3.5*0.021*2.7:.2f} V")
