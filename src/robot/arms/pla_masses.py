"""PLA link masses for the long follower from the ONE source-of-truth file hardware/so101_extended_print/masses_pla.json (issue #136).

  from pla_masses import load_masses, patch_xml
  m = load_masses(slim_jaws=False)               # {body: kg}; measured_g in the JSON wins over the slicer estimate when it is entered
  patch_xml("so101_long.xml", "so101_long_pla.xml", m)

CLI: python pla_masses.py [--slim-jaws] [--xml so101_long.xml] [--out so101_long_pla.xml]
The patch sets each listed body's inertial mass and scales its fullinertia/diaginertia by the same factor (COM unchanged: the COM shift of the extra plate mass is not
modelled). The numbers are slicer ESTIMATES until the printed parts are weighed (#140); the JSON says so in `status`.
"""
from __future__ import annotations
import argparse, json, xml.etree.ElementTree as ET
from pathlib import Path
HERE = Path(__file__).resolve().parent
MASSES = HERE.parents[2] / "hardware/so101_extended_print/masses_pla.json"


def load_masses(slim_jaws: bool = False, path: Path = MASSES) -> dict:
    """Body name -> mass (kg), recomputed from `measured_g` where entered, else the stored estimates."""
    d = json.load(open(path)); g = lambda x: (x["measured_g"] if x.get("measured_g") is not None else x["net_g"])
    p, s, st, sl = d["printed_parts"], d["stock_reference"], d["sim_stock_body_masses_kg"], d["slim_jaws"]
    spring = d["hardware"]["spring_g"]
    m = dict(st)
    m["shoulder"] = st["shoulder"] + (g(p["shoulder_bracket_springpost"]) - s["Rotation_Pitch_SO101"]["net_g"] + spring / 2) / 1000
    m["upper_arm"] = st["upper_arm"] + (g(p["upper_arm_plus140_spring"]) - s["Upper_arm_SO101"]["net_g"] + spring / 2) / 1000
    m["lower_arm"] = st["lower_arm"] + (g(p["forearm_plus150"]) - s["Under_arm_SO101"]["net_g"]) / 1000
    if slim_jaws:
        m["gripper"] = st["gripper"] + (g(sl["Wrist_Roll_Follower_SO101_slim"]) - s["Wrist_Roll_Follower_SO101"]["net_g"]) / 1000
        m["moving_jaw_so101_v1"] = st["moving_jaw_so101_v1"] + (g(sl["Moving_Jaw_SO101_slim"]) - s["Moving_Jaw_SO101"]["net_g"]) / 1000
    return {k: round(v, 5) for k, v in m.items()}


def scale_masses(root, masses: dict) -> dict:
    """In place on an MJCF element tree: set each listed body's inertial mass and scale its inertia by the same factor; returns {body: (old, new)}."""
    changed = {}
    for b in root.iter("body"):
        n = b.get("name")
        if n in masses and b.find("inertial") is not None:
            i = b.find("inertial"); old = float(i.get("mass")); f = masses[n] / old; i.set("mass", f"{masses[n]:.6g}")
            for key in ("fullinertia", "diaginertia"):
                if i.get(key):
                    i.set(key, " ".join(f"{float(x) * f:.6g}" for x in i.get(key).split()))
            changed[n] = (old, masses[n])
    return changed


def patch_xml(xml_in, xml_out, masses: dict) -> dict:
    """Write xml_out with the body masses replaced (inertia scaled by the same factor); returns {body: (old, new)}."""
    tree = ET.parse(xml_in); changed = scale_masses(tree.getroot(), masses)
    tree.write(xml_out)
    return changed


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--slim-jaws", action="store_true"); ap.add_argument("--xml", default=str(HERE / "so101_long.xml")); ap.add_argument("--out", default=str(HERE / "so101_long_pla.xml"))
    a = ap.parse_args(); m = load_masses(a.slim_jaws); ch = patch_xml(a.xml, a.out, m)
    print({k: f"{o:.4f} -> {n:.4f} kg" for k, (o, n) in ch.items()}, "->", a.out)
