#!/usr/bin/env python3
"""Generate the SO-101 variant models (MJCF + URDF + stretched link meshes) from the stock SO-101.

Stock source = TheRobotStudio/SO-ARM100 Simulation/SO101/so101_new_calib.{xml,urdf} (Apache-2.0), as vendored by
Kripner in third_party/vla-chess/assets/so101 (same chain; his xml/urdf carry the convex-decomposed gripper collision).
Variant numbers come from measure_stls.py (STL measurements of rabhishek100/so101-6dof-and-extended-versions, Apache-2.0):

  extended       upper arm +50 mm, forearm +50 mm (shoulder->elbow 116 -> 166 mm, elbow->wrist 135 -> 185 mm)
  so6dof         elbow->wrist and shoulder->elbow UNCHANGED (116 / 135 mm): the elbow-roll servo sits inside the
                 forearm. Adds a forearm roll joint `elbow_roll` (servo ID 7).
  extended6dof   HYPOTHETICAL (no such CAD exists): extended links + roll servo; needs a custom longer forearm.

Link meshes of the extended arms are the stock link meshes stretched by cutting at the constant-section middle and
translating the distal half by +50 mm (checked against the variant repo's STLs in measure_stls.py).

Usage: python build_variants.py --src <dir with so101.xml, so101.urdf, assets/>   (writes next to this file)
"""
from __future__ import annotations

import argparse
import copy
import re
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SPECS = {
    "stock": dict(ue=0.0, fe=0.0, roll=False),
    "extended": dict(ue=0.05, fe=0.05, roll=False),
    "so6dof": dict(ue=0.0, fe=0.0, roll=True),
    "extended6dof": dict(ue=0.05, fe=0.05, roll=True),
    "ext100": dict(ue=0.10, fe=0.10, roll=False),
    "ext125": dict(ue=0.125, fe=0.125, roll=False),
    "extended_xj100": dict(ue=0.05, fe=0.05, roll=False, xlink=0.10),   # option (c): Extended + extra pitch joint and a 100 mm link
}
# Cut (mesh frame, mm) where the link section is constant; the part with x < cut moves by -extra (the lift axis of the upper arm
# and the elbow axis of the forearm sit on the +x side of their meshes, so the child joint moves away by `extra`).
CUTS = {"upper_arm_so101_v1": 15.0, "under_arm_so101_v1": 11.0}
# Roll axis of the elbow rotation servo: this far along the forearm from the elbow axis (m). From the 6-DoF
# assembly the roll servo body occupies ~40-120 mm of the forearm; the exact axis position does not change reach.
ROLL_AT = 0.06
# Estimated PLA mass of 50 mm of added plate (kg): the print kit weighs the +50 plates at 83 g (192 mm) and 72 g (181 mm) vs ~60 g stock -> ~0.5 g per mm (stretched stock STL: ~1300 mm^3 per mm at ~35% fill).
EXT_MASS = 0.025
ROLL_SERVO_MASS = 0.055
ROLL_RANGE = 3.14159


NO_LP = {"waveshare_mounting_plate_so101_v2"}   # the stock set has no low-poly version of this plate


def _lp(stem):
    return stem if stem in NO_LP or stem.endswith("_lp") else stem + "_lp"


def _f(s):
    return [float(v) for v in s.split()]


def _s(v):
    return " ".join(f"{x:.9g}" for x in v)


def stretch_mesh(src: Path, dst: Path, cut_mm: float, extra_m: float):
    import trimesh
    m = trimesh.load(src)
    unit = 1000.0
    v = m.vertices * unit
    v[v[:, 0] < cut_mm, 0] -= extra_m * unit    # keep the shoulder/elbow-side end in place, move the far end
    m.vertices = v / unit
    m.export(dst)


def _shift_inertial(pos, mass, inertia, shift_x, add_mass, add_x):
    """Add `add_mass` at x=add_x (m, link frame) and move the existing mass by shift_x for the distal fraction (~0.55)."""
    pos = np.array(pos, float)
    tot = mass + add_mass
    com_old = pos.copy(); com_old[0] += shift_x * 0.55
    com = (mass * com_old + add_mass * np.array([add_x, pos[1], pos[2]])) / tot
    d2 = (shift_x * 0.5) ** 2
    inertia = np.array(inertia, float)
    inertia[1] += tot * d2 * 0.5   # iyy,izz grow with the longer lever arm (rough)
    inertia[2] += tot * d2 * 0.5
    return com, tot, inertia


# ---------------------------------------------------------------- MJCF
def build_mjcf(src_xml: Path, name: str, spec: dict, out: Path):
    ue, fe, roll, xl = spec["ue"], spec["fe"], spec["roll"], spec.get("xlink", 0.0)
    txt = src_xml.read_text()
    # low-poly meshes for visual + collision of the (non-decomposed) parts
    txt = re.sub(r'<mesh file="((?!collision/)[A-Za-z0-9_]+)\.stl"', lambda m: f'<mesh name="{m[1]}" file="{_lp(m[1])}.stl"', txt)
    root = ET.fromstring(txt)
    root.set("model", f"so101_{name}")
    if spec.get("meshdir"):
        root.find("compiler").set("meshdir", str(spec["meshdir"]))
    asset = root.find("asset")
    for tag in ("upper_arm_so101_v1", "under_arm_so101_v1"):
        if (ue if tag.startswith("upper") else fe) > 0 and spec.get("swap_meshes", True):
            for m in asset.findall("mesh"):
                if m.get("file") == f"{tag}_lp.stl":
                    m.set("file", f"{tag}_ext{round((ue if tag.startswith('upper') else fe) * 1000)}_lp.stl")
    upper = _find_body(root, "upper_arm"); lower = _find_body(root, "lower_arm"); wrist = _find_body(root, "wrist")
    if ue > 0:
        for g in upper.findall("geom"):
            p = _f(g.get("pos"))
            if g.get("mesh", "").startswith("sts3215") and abs(p[0] + 0.11257) < 1e-4:
                p[0] -= ue; g.set("pos", _s(p))
        _fix_inertial(upper, ue, EXT_MASS * ue / 0.05, -0.0651 - 0.5 * ue + 0.0)
        p = _f(lower.get("pos")); p[0] -= ue; lower.set("pos", _s(p))
    if fe > 0:
        for g in lower.findall("geom"):
            p = _f(g.get("pos"))
            if g.get("mesh", "").startswith(("motor_holder_so101_wrist", "sts3215")):
                p[0] -= fe; g.set("pos", _s(p))
        _fix_inertial(lower, fe, EXT_MASS * fe / 0.05, -0.0648 - 0.5 * fe)
        p = _f(wrist.get("pos")); p[0] -= fe; wrist.set("pos", _s(p))
    # rename extended mesh references in geoms
    for g in root.iter("geom"):
        mn = g.get("mesh", "")
        if mn == "upper_arm_so101_v1" and ue > 0:
            g.set("mesh", "upper_arm_so101_v1")  # asset name unchanged, file swapped
    if xl > 0:
        _add_xlink_mjcf(root, lower, wrist, xl)
    if roll:
        _add_roll_mjcf(root, lower, wrist, ue, fe)
    # collision for the new bodies is whatever the stock geoms carry
    ET.indent(root)
    out.write_text(ET.tostring(root, encoding="unicode"))


def _find_body(root, name):
    for b in root.iter("body"):
        if b.get("name") == name:
            return b
    raise KeyError(name)


def _fix_inertial(body, shift, add_mass, add_x):
    i = body.find("inertial")
    pos = _f(i.get("pos")); mass = float(i.get("mass")); fi = _f(i.get("fullinertia"))
    com, tot, inert = _shift_inertial(pos, mass, fi[:3], -shift, add_mass, add_x)
    i.set("pos", _s(com)); i.set("mass", f"{tot:.5g}")
    fi[:3] = inert.tolist(); i.set("fullinertia", _s(fi))


XLINK_MASS = 0.075      # extra servo 55 g + printed link ~20 g (kg)
XLINK_RANGE = 1.7


def _add_xlink_mjcf(root, lower, wrist, L):
    """Extra pitch joint `extra_flex` + link of length L between the forearm and the wrist (same axis direction as wrist_flex)."""
    xl = ET.Element("body", name="xlink", pos=wrist.get("pos"), quat=wrist.get("quat"))
    ET.SubElement(xl, "joint", axis="0 0 1", name="extra_flex", type="hinge", range=f"{-XLINK_RANGE} {XLINK_RANGE}", attrib={"class": "sts3215"})
    ET.SubElement(xl, "inertial", pos=_s([0, -L / 2, 0.018]), mass=f"{XLINK_MASS}", fullinertia=_s([2.0e-5 + XLINK_MASS * L * L / 12, 1.5e-5, 2.0e-5 + XLINK_MASS * L * L / 12, 0, 0, 0]))
    ET.SubElement(xl, "geom", type="box", size=_s([0.014, L / 2, 0.026]), pos=_s([0, -L / 2, 0.018]), rgba="1 0.82 0.12 1", group="2", contype="0", conaffinity="0")
    ET.SubElement(xl, "geom", type="box", size=_s([0.014, L / 2, 0.026]), pos=_s([0, -L / 2, 0.018]), group="3")
    ET.SubElement(xl, "geom", type="box", size=_s([0.0225, 0.0125, 0.0175]), pos=_s([0, 0, 0.018]), rgba="0.1 0.1 0.1 1", group="2", contype="0", conaffinity="0")
    lower.remove(wrist)
    wrist.set("pos", _s([0, -L, 0])); wrist.set("quat", "1 0 0 0")
    xl.append(wrist); lower.append(xl)
    act = root.find("actuator")
    ET.SubElement(act, "position", attrib={"class": "sts3215"}, name="extra_flex", joint="extra_flex", forcerange="-3.35 3.35", ctrlrange=f"{-XLINK_RANGE} {XLINK_RANGE}")


def _add_roll_mjcf(root, lower, wrist, ue, fe):
    """Insert a forearm-roll hinge `elbow_roll` inside lower_arm; everything in lower_arm except its joint rides on it."""
    fore_len = np.hypot(0.1349 + fe, 0.0052)
    ax = np.array([-(0.1349 + fe), 0.0052, 0.0]) / fore_len
    pos = ax * ROLL_AT
    roll = ET.Element("body", name="forearm", pos=_s(pos))
    ET.SubElement(roll, "joint", axis=_s(ax), name="elbow_roll", type="hinge", range=f"{-ROLL_RANGE} {ROLL_RANGE}",
                  attrib={"class": "sts3215"})
    keep = []
    for ch in list(lower):
        if ch.tag in ("joint", "inertial") or (ch.tag == "site" and False):
            keep.append(ch); continue
        lower.remove(ch)
        roll.append(ch)
    # undo the pos offset for the contents (hinge frame is translated by `pos`)
    for ch in roll:
        if ch.tag in ("geom", "body", "site") and ch.get("pos") is not None:
            p = np.array(_f(ch.get("pos"))) - pos; ch.set("pos", _s(p))
    for ch in list(roll):
        if ch.tag == "inertial":
            roll.remove(ch)
    mass_in = lower.find("inertial")
    pm = _f(mass_in.get("pos"))
    new_pos = np.array(pm) - pos
    ET.SubElement(roll, "inertial", pos=_s(new_pos), mass=mass_in.get("mass"), fullinertia=mass_in.get("fullinertia"))
    # roll servo mass at the hinge
    lower.remove(mass_in)
    ET.SubElement(lower, "inertial", pos=_s(pos * 0.5), mass=f"{ROLL_SERVO_MASS}",
                  fullinertia="1.2e-5 1.6e-5 1.6e-5 0 0 0")
    lower.append(roll)
    # actuator for the new joint
    act = root.find("actuator")
    ET.SubElement(act, "position", attrib={"class": "sts3215"}, name="elbow_roll", joint="elbow_roll",
                  forcerange="-3.35 3.35", ctrlrange=f"{-ROLL_RANGE} {ROLL_RANGE}")


# ---------------------------------------------------------------- URDF
def build_urdf(src_urdf: Path, name: str, spec: dict, out: Path):
    ue, fe, roll, xl = spec["ue"], spec["fe"], spec["roll"], spec.get("xlink", 0.0)
    txt = src_urdf.read_text()
    txt = re.sub(r'filename="assets/((?!.*_lp)(?!.*_col)[A-Za-z0-9_]+)\.stl"', lambda m: f'filename="assets/{_lp(m[1])}.stl"', txt)
    txt = txt.replace("assets/wrist_roll_follower_so101_v1_col.obj", "assets/wrist_roll_follower_so101_v1_lp.stl")
    txt = txt.replace("assets/moving_jaw_so101_v1_col.obj", "assets/moving_jaw_so101_v1_lp.stl")
    if spec.get("meshdir"):
        txt = txt.replace('filename="assets/', f'filename="{spec["meshdir"]}/')
    root = ET.fromstring(txt)
    root.set("name", f"so101_{name}")
    links = {l.get("name"): l for l in root.findall("link")}
    joints = {j.get("name"): j for j in root.findall("joint") if j.get("type")}

    def shift_origin(el, dx):
        o = el.find("origin"); p = _f(o.get("xyz")); p[0] += dx; o.set("xyz", _s(p))

    if ue > 0:
        shift_origin(joints["elbow_flex"], -ue)
        for tag in ("visual", "collision"):
            for e in links["upper_arm_link"].findall(tag):
                mesh = e.find("geometry/mesh"); fn = mesh.get("filename")
                if "sts3215" in fn: shift_origin(e, -ue)
                if "upper_arm_so101_v1" in fn and spec.get("swap_meshes", True): mesh.set("filename", fn.replace("upper_arm_so101_v1", f"upper_arm_so101_v1_ext{round(ue * 1000)}"))
    if fe > 0:
        shift_origin(joints["wrist_flex"], -fe)
        for tag in ("visual", "collision"):
            for e in links["lower_arm_link"].findall(tag):
                mesh = e.find("geometry/mesh"); fn = mesh.get("filename")
                if "sts3215" in fn or "motor_holder_so101_wrist" in fn: shift_origin(e, -fe)
                if "under_arm_so101_v1" in fn and spec.get("swap_meshes", True): mesh.set("filename", fn.replace("under_arm_so101_v1", f"under_arm_so101_v1_ext{round(fe * 1000)}"))
    for lk, sh in (("upper_arm_link", ue), ("lower_arm_link", fe)):
        if sh > 0:
            i = links[lk].find("inertial")
            o = i.find("origin"); pos = _f(o.get("xyz")); m = float(i.find("mass").get("value"))
            ie = i.find("inertia"); iy = [float(ie.get(k)) for k in ("ixx", "iyy", "izz")]
            com, tot, inert = _shift_inertial(pos, m, iy, -sh, EXT_MASS * sh / 0.05, pos[0] - 0.5 * sh)
            o.set("xyz", _s(com)); i.find("mass").set("value", f"{tot:.5g}")
            for k, v in zip(("ixx", "iyy", "izz"), inert): ie.set(k, f"{v:.6g}")
    if xl > 0:
        _add_xlink_urdf(root, links, joints, xl)
    if roll:
        _add_roll_urdf(root, links, joints, fe)
    ET.indent(root)
    out.write_text('<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(root, encoding="unicode"))


def _add_xlink_urdf(root, links, joints, L):
    wf = joints["wrist_flex"]
    lk = ET.Element("link", name="xlink_link")
    i = ET.SubElement(lk, "inertial"); ET.SubElement(i, "origin", xyz=_s([0, -L / 2, 0.018]), rpy="0 0 0")
    ET.SubElement(i, "mass", value=f"{XLINK_MASS}")
    ET.SubElement(i, "inertia", ixx=f"{2.0e-5 + XLINK_MASS * L * L / 12:.6g}", ixy="0", ixz="0", iyy="1.5e-5", iyz="0", izz=f"{2.0e-5 + XLINK_MASS * L * L / 12:.6g}")
    for tag in ("visual", "collision"):
        v = ET.SubElement(lk, tag); ET.SubElement(v, "origin", xyz=_s([0, -L / 2, 0.018]), rpy="0 0 0")
        g = ET.SubElement(v, "geometry"); ET.SubElement(g, "box", size=_s([0.028, L, 0.052]))
        if tag == "visual":
            ET.SubElement(v, "material", name="3d_printed")
    lower = links["lower_arm_link"]; root.insert(list(root).index(lower) + 1, lk)
    j = ET.Element("joint", name="extra_flex", type="revolute")
    o = wf.find("origin"); ET.SubElement(j, "origin", xyz=o.get("xyz"), rpy=o.get("rpy"))
    ET.SubElement(j, "parent", link="lower_arm_link"); ET.SubElement(j, "child", link="xlink_link")
    ET.SubElement(j, "axis", xyz="0 0 1")
    ET.SubElement(j, "limit", effort="10", velocity="10", lower=f"{-XLINK_RANGE}", upper=f"{XLINK_RANGE}")
    root.insert(list(root).index(wf), j)
    wf.find("parent").set("link", "xlink_link")
    o.set("xyz", _s([0, -L, 0])); o.set("rpy", "0 0 0")


def _add_roll_urdf(root, links, joints, fe):
    fore_len = np.hypot(0.1349 + fe, 0.0052)
    ax = np.array([-(0.1349 + fe), 0.0052, 0.0]) / fore_len
    pos = ax * ROLL_AT
    lower = links["lower_arm_link"]
    fore = ET.Element("link", name="forearm_link")
    for ch in list(lower):
        if ch.tag in ("visual", "collision"):
            lower.remove(ch); fore.append(ch)
            o = ch.find("origin"); p = np.array(_f(o.get("xyz"))) - pos; o.set("xyz", _s(p))
    inert = lower.find("inertial"); fore.insert(0, copy.deepcopy(inert))
    o = fore.find("inertial/origin"); o.set("xyz", _s(np.array(_f(o.get("xyz"))) - pos))
    lower.remove(inert)
    li = ET.SubElement(lower, "inertial")
    ET.SubElement(li, "origin", xyz=_s(pos * 0.5), rpy="0 0 0")
    ET.SubElement(li, "mass", value=f"{ROLL_SERVO_MASS}")
    ET.SubElement(li, "inertia", ixx="1.2e-5", ixy="0", ixz="0", iyy="1.6e-5", iyz="0", izz="1.6e-5")
    idx = list(root).index(lower)
    root.insert(idx + 1, fore)
    j = ET.Element("joint", name="elbow_roll", type="revolute")
    # URDF axis is expressed in the joint frame; the joint frame = lower_arm frame translated to `pos` (rpy 0)
    ET.SubElement(j, "origin", xyz=_s(pos), rpy="0 0 0")
    ET.SubElement(j, "parent", link="lower_arm_link"); ET.SubElement(j, "child", link="forearm_link")
    ET.SubElement(j, "axis", xyz=_s(ax))
    ET.SubElement(j, "limit", effort="10", velocity="10", lower=f"{-ROLL_RANGE}", upper=f"{ROLL_RANGE}")
    root.insert(list(root).index(joints["elbow_flex"]) + 1, j)
    # wrist_flex now hangs off forearm_link, origin relative to the roll frame
    wf = joints["wrist_flex"]
    wf.find("parent").set("link", "forearm_link")
    o = wf.find("origin"); p = np.array(_f(o.get("xyz"))) - pos; o.set("xyz", _s(p))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True, help="dir with so101.xml, so101.urdf and assets/")
    a = ap.parse_args()
    src = Path(a.src)
    (HERE / "assets").mkdir(exist_ok=True)
    for f in list((src / "assets").glob("*_lp.stl")) + [src / "assets" / f"{s}.stl" for s in NO_LP]:
        shutil.copy(f, HERE / "assets" / f.name)
    shutil.copytree(src / "assets" / "collision", HERE / "assets" / "collision", dirs_exist_ok=True)
    for spec in SPECS.values():
        for stem, cut, ext in (("upper_arm_so101_v1", CUTS["upper_arm_so101_v1"], spec["ue"]), ("under_arm_so101_v1", CUTS["under_arm_so101_v1"], spec["fe"])):
            if ext > 0:
                stretch_mesh(src / "assets" / f"{stem}_lp.stl", HERE / "assets" / f"{stem}_ext{round(ext * 1000)}_lp.stl", cut, ext)
    for name, spec in SPECS.items():
        build_mjcf(src / "so101.xml", name, spec, HERE / f"so101_{name}.xml")
        build_urdf(src / "so101.urdf", name, spec, HERE / f"so101_{name}.urdf")
        print("wrote", name)


if __name__ == "__main__":
    main()
