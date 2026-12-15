"""PLA link masses for the long follower from the ONE source-of-truth file hardware/so101_long_print/masses_pla.json (issue #136).

  from pla_masses import load_masses, patch_xml
  m = load_masses(slim_jaws=False)               # {body: kg}; measured_g in the JSON wins over the slicer estimate when it is entered
  patch_xml("so101_long.xml", "so101_long_pla.xml", m)

CLI: python pla_masses.py [--slim-jaws] [--xml so101_long.xml] [--out so101_long_pla.xml]
The patch sets each listed body's inertial mass and scales its fullinertia/diaginertia by the same factor (COM unchanged: the COM shift of the extra plate mass is not
modelled). The numbers are slicer ESTIMATES until the printed parts are weighed (#140); the JSON says so in `status`.
"""
from __future__ import annotations
import argparse
import os, json, xml.etree.ElementTree as ET
from pathlib import Path
HERE = Path(__file__).resolve().parent
MASSES = HERE.parents[2] / "hardware/so101_long_print/masses_pla.json"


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


def wrist_camera_mass_kg(path: Path = MASSES) -> float:
    """Mass (kg) of the wrist camera + its plate/tab + screws + cable stub, a POINT mass at the hand-eye camera centre (position: ik_chess real/wrist_housing.housing_mass): measured_g where entered,
    else the stored estimate. The print kit's wrist_camera_mount (12.3 g) is INSIDE this number: never add both. load_masses() does NOT include it (it returns body masses); every IK sim adds it as a point
    mass, and structural/anti-tip/elbow models must add it the same way (a body-mass edit would put it at the gripper origin, 49 mm off and 68 mm short of where it is)."""
    c = json.load(open(path))["wrist_camera"]
    return float(c["measured_g"] if c.get("measured_g") is not None else c["total_g"]) / 1000.0


HAND_EYE = HERE.parents[2] / "calib" / "wrist_hand_eye.json"


def distal_point_masses(hand_eye: Path = HAND_EYE, path: Path = MASSES) -> list:
    """The point masses that ride on the follower's `gripper` body besides its own mass: the wrist camera (+ plate/tab + screws + cable stub), at the hand-eye camera centre in the gripper frame.
    -> [dict(name, body, mass_kg, pos_m)]. EVERY model that has a follower gripper (IK sims, torque/thermal, structural, anti-tip, elbow studies) takes the camera from here, so none can omit it again;
    a LEADER arm has no camera and must not add it. The mass is wrist_camera_mass_kg() (measured_g wins); it already contains the printed wrist_camera_mount."""
    T = json.load(open(hand_eye))["T_gripper_cam"]
    return [dict(name="wrist_camera", body="gripper", mass_kg=wrist_camera_mass_kg(path), pos_m=(float(T[0][3]), float(T[1][3]), float(T[2][3])))]


def add_distal_point_masses(root, **kw) -> list:
    """Insert the distal point masses as geom-less child bodies of the `gripper` body of an MJCF ElementTree `root` (before MuJoCo compiles it). Idempotent. -> the list inserted."""
    out = []
    for b in root.iter("body"):
        if b.get("name") == "gripper":
            have = {c.get("name") for c in b.findall("body")}
            for pm in distal_point_masses(**kw):
                if pm["name"] in have:
                    continue
                cb = ET.SubElement(b, "body", name=pm["name"], pos=" ".join(f"{v:.6f}" for v in pm["pos_m"]))
                ET.SubElement(cb, "inertial", pos="0 0 0", mass=f"{pm['mass_kg']:.6g}", diaginertia="1e-5 1e-5 1e-5")
                out.append(pm)
    return out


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
    tmp = f"{xml_out}.tmp{os.getpid()}"             # atomic: a concurrent reader (parallel render workers) never sees a half-written model
    tree.write(tmp)
    os.replace(tmp, xml_out)
    return changed


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--slim-jaws", action="store_true"); ap.add_argument("--xml", default=str(HERE / "so101_long.xml")); ap.add_argument("--out", default=str(HERE / "so101_long_pla.xml"))
    a = ap.parse_args(); m = load_masses(a.slim_jaws); ch = patch_xml(a.xml, a.out, m)
    print({k: f"{o:.4f} -> {n:.4f} kg" for k, (o, n) in ch.items()}, "->", a.out)
