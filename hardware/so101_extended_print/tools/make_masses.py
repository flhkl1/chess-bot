"""Write hardware/so101_extended_print/masses_pla.json: the ONE source of truth for the PLA masses of the long follower (issue #136).
Printed-part masses come from the slicer estimates (slicer/projects_estimates.json for the PLA projects, slicer/estimates_per_part.json for the stock parts; support
material subtracted), until you WEIGH the real parts: put the weighed grams into `measured_g` of the JSON and every consumer prefers them.
Sim body masses = the stock sim body mass + (PLA long part - PLA stock part): the stock SO-101 MJCF/URDF masses already contain the servos and screws.
  python make_masses.py            (rewrites the JSON, keeping any measured_g already entered)"""
import json, pathlib
ROOT = pathlib.Path(__file__).resolve().parents[1]
OUT = ROOT / "masses_pla.json"
pe = json.load(open(ROOT / "slicer/projects_estimates.json")); pp = json.load(open(ROOT / "slicer/estimates_per_part.json"))
net = lambda e: round(e["filament_g"] - e.get("support_g", 0.0), 1)
proj = lambda k: pe[f"bambu_x1c/PLA/{k}"]
stock = lambda k: pp[k]["bambu_x1c"]
old = json.load(open(OUT)) if OUT.exists() else {"printed_parts": {}}
meas = {k: v.get("measured_g") for k, v in old.get("printed_parts", {}).items()}
parts = {
 "upper_arm_plus140_spring": dict(net_g=net(proj("1_upper_arm_plus140")), source="PLA project 1_upper_arm_plus140 (40% infill modifier on the long span, 5 walls), Orca 2.5.1 estimate", sim_body="upper_arm", stock_ref="Upper_arm_SO101"),
 "forearm_plus150": dict(net_g=net(proj("1_forearm_plus150")), source="PLA project 1_forearm_plus150, Orca estimate", sim_body="lower_arm", stock_ref="Under_arm_SO101"),
 "shoulder_bracket_springpost": dict(net_g=net(proj("1_shoulder_bracket_springpost")), source="PLA project 1_shoulder_bracket_springpost, Orca estimate", sim_body="shoulder", stock_ref="Rotation_Pitch_SO101"),
 "wrist_camera_mount": dict(net_g=net(proj("2_wrist_camera_mount")), source="PLA project 2_wrist_camera_mount, Orca estimate", sim_body="gripper", stock_ref=None),
 "cclamp_shoes_pair": dict(net_g=net(proj("8_cclamp_shoes")), source="PLA project 8_cclamp_shoes (two shoes), Orca estimate; NOT on the arm (hold-down)", sim_body=None, stock_ref=None),
}
for k in parts: parts[k]["measured_g"] = meas.get(k)
stock_ref = {k: dict(net_g=net(stock(k)), source="slicer/estimates_per_part.json, Orca estimate (4 walls, 20% gyroid, Bambu PLA Basic)") for k in ("Upper_arm_SO101", "Under_arm_SO101", "Rotation_Pitch_SO101", "Wrist_Roll_Follower_SO101", "Moving_Jaw_SO101")}
# slim fingertips: the PLA project 9_fingertips_slim slices both jaws on one plate (6 walls, 30% infill); split its net mass by the STL volumes (50.7 and 15.4 cm3, FINGERTIPS.md)
fp = net(proj("9_fingertips_slim")); vf, vm = 50.7, 15.4
slim = {"Wrist_Roll_Follower_SO101_slim": dict(net_g=round(fp * vf / (vf + vm), 1), source="PLA project 9_fingertips_slim (both jaws, 6 walls, 30% infill), net of supports, split by volume (estimate)", measured_g=(old.get("slim_jaws", {}).get("Wrist_Roll_Follower_SO101_slim", {}) or {}).get("measured_g")),
        "Moving_Jaw_SO101_slim": dict(net_g=round(fp * vm / (vf + vm), 1), source="PLA project 9_fingertips_slim, split by volume (estimate)", measured_g=(old.get("slim_jaws", {}).get("Moving_Jaw_SO101_slim", {}) or {}).get("measured_g"))}
g = lambda d: d["measured_g"] if d.get("measured_g") is not None else d["net_g"]
STOCK_SIM = {"base": 0.147, "shoulder": 0.100006, "upper_arm": 0.103, "lower_arm": 0.104, "wrist": 0.079, "gripper": 0.087, "moving_jaw_so101_v1": 0.012}     # src/robot/arms/so101_stock.xml
SPRING_G = 13.0       # CREEYA 1.2 x 12 x 70 mm: wire length pi x 10.8 x 43 coils = 1459 mm x 1.131 mm2 x 7.9 g/cm3 (estimate)
d_up = g(parts["upper_arm_plus140_spring"]) - stock_ref["Upper_arm_SO101"]["net_g"]; d_lo = g(parts["forearm_plus150"]) - stock_ref["Under_arm_SO101"]["net_g"]
d_sh = g(parts["shoulder_bracket_springpost"]) - stock_ref["Rotation_Pitch_SO101"]["net_g"]
d_fix = g(slim["Wrist_Roll_Follower_SO101_slim"]) - stock_ref["Wrist_Roll_Follower_SO101"]["net_g"]; d_mov = g(slim["Moving_Jaw_SO101_slim"]) - stock_ref["Moving_Jaw_SO101"]["net_g"]
sim = {
 "base": STOCK_SIM["base"], "shoulder": round(STOCK_SIM["shoulder"] + (d_sh + SPRING_G / 2) / 1000, 4), "upper_arm": round(STOCK_SIM["upper_arm"] + (d_up + SPRING_G / 2) / 1000, 4),
 "lower_arm": round(STOCK_SIM["lower_arm"] + d_lo / 1000, 4), "wrist": STOCK_SIM["wrist"], "gripper": STOCK_SIM["gripper"], "moving_jaw_so101_v1": STOCK_SIM["moving_jaw_so101_v1"]}
sim_slim = dict(sim, gripper=round(sim["gripper"] + d_fix / 1000, 4), moving_jaw_so101_v1=round(sim["moving_jaw_so101_v1"] + d_mov / 1000, 4))
oldcam = old.get("wrist_camera", {})
wrist_camera = dict(total_g=oldcam.get("total_g", 35.0), measured_g=oldcam.get("measured_g"), includes=oldcam.get("includes", "see the committed JSON"), status=oldcam.get("status", "ESTIMATE"), placement=oldcam.get("placement", ""))
out = dict(
 wrist_camera=wrist_camera,
 _readme="ONE source of truth for the PLA masses of the long follower (#136). Edit measured_g after weighing the printed parts (kitchen scale, support removed); consumers prefer measured_g. Regenerate with tools/make_masses.py. Sim reader: src/robot/arms/pla_masses.py. NOT FINAL: all numbers are slicer estimates until weighed.",
 material="PLA (Bambu PLA Basic, 1.24 g/cm3), Bambu X1C, one-piece links", status="ESTIMATES, NOT WEIGHED",
 printed_parts=parts, stock_reference=stock_ref, slim_jaws=slim,
 hardware=dict(sts3215_servo_g=55.0, sts3215_note="assumed, already inside the stock sim body masses", spring_g=SPRING_G, spring_note="estimate; split half to shoulder (hook post), half to upper_arm (arm hook)"),
 deltas_g=dict(upper_arm=round(d_up, 1), forearm=round(d_lo, 1), shoulder_bracket=round(d_sh, 1), slim_fixed_jaw=round(d_fix, 1), slim_moving_jaw=round(d_mov, 1)),
 sim_body_masses_kg=dict(stock_jaws=sim, slim_jaws=sim_slim),
 sim_stock_body_masses_kg=STOCK_SIM,
 sim_masses_current_default_kg={"upper_arm": 0.173, "lower_arm": 0.179, "note": "so101_long.xml as generated by make_arm.py: stock + 0.5 g per mm of added plate"},
 method="sim body mass = stock sim body mass + (PLA long part net - PLA stock part net) [+ half the spring]; COM and inertia scaled proportionally by pla_masses.py (the COM shift of the extra mass is not modelled)")
json.dump(out, open(OUT, "w"), indent=1)
print(json.dumps(dict(deltas_g=out["deltas_g"], sim_stock_jaws=sim, sim_slim_jaws=sim_slim), indent=1))
