"""Wrist-camera HARDWARE for the sim arms: the official hex-nut mount and the 32x32 UVC camera module (InnoMaker U20CAM-1080P form factor).

Source: TheRobotStudio/SO-ARM100 Simulation/SO101/so101_new_calib_camera.xml (Apache-2.0). Both bodies hang off the `gripper` body
(gripper_link); the poses below are that file's, so the sim's `wrist` camera (src/robot/wrist_cam.py `hexnut_official`) sits at the lens front face.

* mount, visual: our print-kit STL `hardware/so101_extended_print/stl/optional/wrist_hexnut_camera_mount.stl` (byte-identical to upstream's, mm);
* mount, collision: 8 convex pieces from CoACD (assets/wrist_hw/mount_c*.stl, decompose_mount.py; hull volume 1.10x the mesh, the full convex hull would be 4.3x
  and fill the jaw side);
* camera module: assets/wrist_hw/camera_module.stl (upstream's mesh, metres), a 32x32 mm board with its lens barrel, visual + collision (hull is exact enough);
* mass: the gripper has an explicit <inertial>, so the housing's mass (mount 14 g printed, module 15 g) is added as geom-less child bodies.

Geoms are added directly to the gripper body (not to child bodies) so MuJoCo's parent/child filter skips them against the wrist and the moving jaw, and the planner's
Clearance / touch hook (every contype>0 geom under the shoulder) include them without any list. Names: wristhw_mount_c0..7, wristhw_mount_vis, wristhw_cam_col, wristhw_cam_vis.

Switches (read at call time): the geometry and the `hexnut_official` camera pose are ON by default; IK_WRIST_HW=0 turns them off;
IK_WRIST_MOUNT=kripner_fit|hexnut_official overrides the pose either way (kripner_fit = the pose fitted to Kripner's robot, kept for comparisons with his data)."""
from __future__ import annotations

import os
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ASSETS = HERE / "assets" / "wrist_hw"
MOUNT_STL = HERE.parents[1] / "hardware" / "so101_extended_print" / "stl" / "optional" / "wrist_hexnut_camera_mount.stl"

# poses in the gripper_link frame (metres, wxyz), from so101_new_calib_camera.xml
MOUNT_POS = (-0.0150, 0.0240, -0.0315)
MOUNT_QUAT = (0.4997981226682881, -0.5001999599912927, 0.4998017973423795, -0.5001999599912927)
CAM_POS_IN_MOUNT = (-0.04941, -0.03813, 0.0175)               # the module's frame inside the mount's
CAM_QUAT_IN_MOUNT = (0.37978693649389456, -0.5964584309361936, -0.37978833153177, -0.596456240026065)
MOUNT_MASS, MOUNT_COM_MM = 0.014, (-25.54, -30.62, 17.08)     # printed PLA (PARTS.md row 6: 14 g); COM of the STL in the mount frame
CAM_MASS, CAM_COM = 0.015, (0.0, 0.0, 0.010)                  # upstream's 15 g; COM in the module frame (middle of the 33 mm module)
LENS_FRONT_Z = 0.0263                                          # lens front face along the module's +z


def enabled() -> bool:
    """ON by default (the print kit's default build carries the mount and camera). IK_WRIST_HW=0 builds the bare gripper (for comparisons with older runs)."""
    return os.environ.get("IK_WRIST_HW", "1").lower() in ("1", "true", "yes", "on")


def mount_name() -> str:
    """The wrist-camera pose to render with: IK_WRIST_MOUNT if set, else hexnut_official with the hardware, kripner_fit without."""
    v = os.environ.get("IK_WRIST_MOUNT")
    if v:
        return v
    return "hexnut_official" if enabled() else "kripner_fit"


def _q(R):
    import mujoco
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).flatten())
    return q


def _R(q):
    import mujoco
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, np.asarray(q, float))
    return R.reshape(3, 3)


def camera_in_gripper():
    """(R, t): the module frame in gripper_link (module +z = optical axis out of the lens)."""
    Rm, tm = _R(MOUNT_QUAT), np.array(MOUNT_POS)
    return Rm @ _R(CAM_QUAT_IN_MOUNT), Rm @ np.array(CAM_POS_IN_MOUNT) + tm


def add(spec, gripper="gripper"):
    """Add the mount and the camera module (geoms + mass) to the body `gripper` of an MjSpec (an arm before it is attached to the scene)."""
    import mujoco
    b = next(bb for bb in spec.bodies if bb.name == gripper)
    spec.add_material(name="wristhw_mount_mat", rgba=[1.0, 0.82, 0.12, 1])
    spec.add_material(name="wristhw_cam_mat", rgba=[0.10, 0.10, 0.10, 1])
    spec.add_mesh(name="wristhw_mount_vis", file=str(MOUNT_STL), scale=[0.001] * 3)
    spec.add_mesh(name="wristhw_cam_vis", file=str(ASSETS / "camera_module.stl"))
    G = mujoco.mjtGeom.mjGEOM_MESH
    for i in range(8):
        spec.add_mesh(name=f"wristhw_mount_c{i}", file=str(ASSETS / f"mount_c{i}.stl"), scale=[0.001] * 3)
    Rc, tc = camera_in_gripper()
    kw_vis = dict(type=G, contype=0, conaffinity=0, group=2, density=0)
    kw_col = dict(type=G, contype=1, conaffinity=1, group=3, density=0, rgba=[0.6, 0.6, 0.6, 0.3])
    b.add_geom(name="wristhw_mount_vis", meshname="wristhw_mount_vis", pos=list(MOUNT_POS), quat=list(MOUNT_QUAT), material="wristhw_mount_mat", **kw_vis)
    for i in range(8):
        b.add_geom(name=f"wristhw_mount_c{i}", meshname=f"wristhw_mount_c{i}", pos=list(MOUNT_POS), quat=list(MOUNT_QUAT), **kw_col)
    b.add_geom(name="wristhw_cam_vis", meshname="wristhw_cam_vis", pos=list(tc), quat=list(_q(Rc)), material="wristhw_cam_mat", **kw_vis)
    b.add_geom(name="wristhw_cam_col", meshname="wristhw_cam_vis", pos=list(tc), quat=list(_q(Rc)), **kw_col)
    # mass: geom-less child bodies (the gripper's explicit <inertial> ignores geom mass)
    Rm, tm = _R(MOUNT_QUAT), np.array(MOUNT_POS)
    for name, mass, p in (("wristhw_mount_mass", MOUNT_MASS, tm + Rm @ (np.array(MOUNT_COM_MM) * 1e-3)),
                          ("wristhw_cam_mass", CAM_MASS, tc + Rc @ np.array(CAM_COM))):
        c = b.add_body(name=name, pos=list(p))
        c.mass, c.inertia = mass, [1e-5, 1e-5, 1e-5]
        c.explicitinertial = 1
