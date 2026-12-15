"""Write a copy of a MuJoCo long-arm xml (src/robot/arms/so101_long.xml) with the slim fingertips and compile-check it.
  python tools/patch_sim_gripper.py SRC.xml OUT_DIR   -> OUT_DIR/so101_long_slim.xml (+ assets/ with the repo meshes and the slim ones)
This is the exact recipe for the IK agent: visual meshes swapped, the stock collision pieces that lie within 62 mm of the jaw tip removed,
three convex slab hulls per jaw added in their place (same mesh frames, same geom pos/quat as the stock geoms)."""
import json, pathlib, re, shutil, sys
import mujoco
HERE = pathlib.Path(__file__).resolve().parent
G = json.load(open(HERE / "fingertips_geometry.json"))["parts"]["sim"]
SIM = HERE.parent / "stl/fingertips/sim"


def patch(src, out):
    src = pathlib.Path(src); out = pathlib.Path(out); out.mkdir(parents=True, exist_ok=True)
    assets = out / "assets"
    if assets.exists(): shutil.rmtree(assets)
    shutil.copytree(src.parent / "assets", assets, symlinks=False, ignore=shutil.ignore_patterns("so101_*"))
    for f in SIM.glob("*.stl"): shutil.copy(f, assets / f.name)
    x = src.read_text()
    for body, tag in (("wrist_roll_follower_so101_v1", "fixed"), ("moving_jaw_so101_v1", "moving")):
        x = x.replace(f'file="{body}_lp.stl"', f'file="{body}_slim.stl"', 1)                      # visual mesh
        for i in G["remove_collision_pieces"][tag]:                                             # drop stock collision pieces near the tip
            x = re.sub(rf'\s*<geom [^>]*mesh="{body}_c{i}"[^>]*/>', "", x)
        # add the slab hulls as meshes and as geoms, reusing the pose of the first remaining collision geom of this body
        m = re.search(rf'<geom type="mesh" class="collision" (pos="[^"]*" quat="[^"]*") mesh="{body}_c\d+" />', x)
        pose = m.group(1)
        assets_xml = "".join(f'    <mesh name="{body}_slim_tip{k}" file="{body}_slim_tip{k}_collision.stl" />\n' for k in range(3))
        geoms = "".join(f'<geom type="mesh" class="collision" {pose} mesh="{body}_slim_tip{k}" />\n                ' for k in range(3))
        x = x.replace(m.group(0), geoms + m.group(0), 1)
        x = x.replace("</asset>", assets_xml + "  </asset>", 1)
    dst = out / "so101_long_slim.xml"; dst.write_text(x)
    model = mujoco.MjModel.from_xml_path(str(dst))
    return dst, model


if __name__ == "__main__":
    dst, model = patch(sys.argv[1], sys.argv[2])
    n = sum(1 for i in range(model.ngeom) if "slim" in (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, model.geom_dataid[i]) or ""))
    print("compiled", dst, "ngeom", model.ngeom, "slim geoms", n)
