"""Back-of-envelope gravity torque on the LEADER arm's joints, fully stretched out horizontally (worst case),
stock vs extended links. Point-mass model with ASSUMED masses; it is NOT a measurement. The leader's servos are
unpowered during teleop (LeRobot leader runs with torque off), so these torques are held only by gear friction.
Link lengths (shoulder-lift -> elbow -> wrist-flex): stock 116 / 135 mm, extended 165 / 185 mm (from #31).
usage: python3 leader_droop.py"""
G = 9.81
SERVO = 0.055          # kg, one STS3215 (assumed ~55 g)
def torques(L1, L2):
    # masses (kg) and distance from the shoulder-lift axis (m)
    pts = [("upper arm print", 0.070 + 0.0005 * max(0.0, (L1 - .116) * 1000) * 0.8, L1 / 2), ("elbow servo", SERVO, L1),
           ("forearm print", 0.056 + 0.0005 * max(0.0, (L2 - .135) * 1000) * 0.6, L1 + L2 / 2), ("wrist-flex servo", SERVO, L1 + L2),
           ("wrist roll servo + holder", SERVO + 0.035, L1 + L2 + 0.05), ("handle + trigger + trigger servo", 0.035 + 0.013 + SERVO, L1 + L2 + 0.11)]
    shoulder = sum(m * d for _, m, d in pts) * G
    elbow = sum(m * (d - L1) for n, m, d in pts if n not in ("upper arm print", "elbow servo")) * G
    wrist = sum(m * (d - L1 - L2) for n, m, d in pts if n in ("wrist roll servo + holder", "handle + trigger + trigger servo")) * G
    return shoulder, elbow, wrist
for name, L1, L2 in (("stock leader", .116, .135), ("+50 leader", .165, .185), ("+125 leader", .241, .260), ("+150 leader", .266, .285)):
    s, e, w = torques(L1, L2)
    print(f"{name:16s} shoulder_lift {s:.2f} N*m ({s*10.2:.1f} kg*cm)   elbow_flex {e:.2f} N*m ({e*10.2:.1f} kg*cm)   wrist_flex {w:.2f} N*m ({w*10.2:.1f} kg*cm)")
s0 = torques(.116, .135); s1 = torques(.266, .285)
print("ratio +150/stock:", [round(b / a, 2) for a, b in zip(s0, s1)])
