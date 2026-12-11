"""The camera-to-jaw calibration from the wrist image itself.

The loop measures the camera against the board and gets the TCP through the camera-to-TCP transform (the hand-eye). An error in that
transform is invisible to the loop: every look is consistent and the jaw still closes beside the piece (stress tier: 3-6 mm). But the
wrist camera SEES the fixed jaw, rigidly, in every frame: where its edges fall in the image says where the jaw really is in the camera
frame. Three steps:

  static edges   the jaw's edges are the only ones that stay at the same pixels while the arm moves (the board, the pieces and the
                 table move through the image): per pixel, a low quantile over frames, taken at different arm poses, of the image
                 gradient's size (a moving edge is strong in one frame, a static one in all), kept only where the image next to
                 it keeps its colour over the frames (the jaw's own surface does; a wood-grain table has gradient everywhere in
                 every frame, but its colour at a pixel changes);
  model edges    the fixed gripper body's mesh (the SO-101 model's gripper; the long arm does not change it) drawn with the
                 calibrated transform: the pixels where the surface is cut (outline, one part in front of another) or folds sharply,
                 taken back to 3D points on the body;
  fit            the 6-DoF correction of the camera<-gripper transform under which those 3D points project onto static edges
                 (truncated chamfer distance for the reach, then the edge strength itself for the precision).

Nothing here is learnt and nothing needs a target in the scene. JawMesh needs MuJoCo once (to read the model's meshes); save() / load()
keep the triangles so the robot side does not.
"""
import cv2
import numpy as np


def rodrigues(rv):
    return cv2.Rodrigues(np.asarray(rv, float).reshape(3, 1))[0]


class JawMesh:
    """Triangles of the fixed gripper body (every visual mesh of the body `gripper`) in the gripper_link frame, metres."""

    def __init__(self, V, F):
        self.V, self.F = np.asarray(V, float), np.asarray(F, int)

    @staticmethod
    def from_world(W, body=None, jaw_q=None):
        """W: grasp_world.JawWorld (any pose). body: MuJoCo body id (default: the fixed gripper body). jaw_q: also the moving jaw,
        at this joint angle (for frames taken with the jaw at one known opening, e.g. closed)."""
        import mujoco
        m, d = W.m, mujoco.MjData(W.m)
        if jaw_q is not None:
            d.qpos[W.ja] = jaw_q
        mujoco.mj_kinematics(m, d)
        bs = {W.gb if body is None else body}
        if jaw_q is not None:
            bs.add(W.jb)
        Vs, Fs, n = [], [], 0
        for g in range(m.ngeom):
            if m.geom_bodyid[g] not in bs or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_contype[g] != 0:
                continue
            mid = m.geom_dataid[g]
            v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
            f = m.mesh_face[m.mesh_faceadr[mid]:m.mesh_faceadr[mid] + m.mesh_facenum[mid]]
            w = d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T
            Vs.append((w - d.xpos[W.gb]) @ d.xmat[W.gb].reshape(3, 3))
            Fs.append(f + n)
            n += len(v)
        return JawMesh(np.vstack(Vs), np.vstack(Fs))

    def save(self, path, T_g_tcp=None):
        """T_g_tcp: the TCP site in gripper_link (arm_long.LongArm().T_g_tcp), kept with the mesh for worlds that have no arm model."""
        np.savez_compressed(path, V=self.V.astype(np.float32), F=self.F.astype(np.int32),
                            T_g_tcp=np.eye(4) if T_g_tcp is None else np.asarray(T_g_tcp, float))

    @staticmethod
    def load(path):
        z = np.load(path)
        m = JawMesh(z["V"], z["F"])
        m.T_g_tcp = z["T_g_tcp"] if "T_g_tcp" in z else None
        return m

    def draw(self, T_cam_g, K, size, scale=1.0, near=0.012):
        """Painter's rendering of the front faces, far to near. -> (index image: the triangle seen at each pixel or -1; the triangles'
        corner points in the camera frame (M, 3, 3))."""
        w, h = int(round(size[0] * scale)), int(round(size[1] * scale))
        P = self.V @ T_cam_g[:3, :3].T + T_cam_g[:3, 3]
        tri = P[self.F]                                               # (M, 3, 3)
        nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        front = (nrm * tri.mean(1)).sum(1) < 0                        # the face looks at the camera
        ok = front & (tri[:, :, 2] > near).all(1)
        uv = np.stack([K[0, 0] * tri[:, :, 0] / np.maximum(tri[:, :, 2], 1e-6) + K[0, 2],
                       K[1, 1] * tri[:, :, 1] / np.maximum(tri[:, :, 2], 1e-6) + K[1, 2]], -1) * scale
        lo, hi = uv.min(1), uv.max(1)
        ok &= (hi[:, 0] >= 0) & (lo[:, 0] < w) & (hi[:, 1] >= 0) & (lo[:, 1] < h) & (np.abs(uv).max((1, 2)) < 20 * max(w, h))
        ids = np.nonzero(ok)[0]
        ids = ids[np.argsort(-tri[ids].mean(1)[:, 2])]
        I = np.full((h, w), -1, np.int32)
        pts = np.round(uv * 8).astype(np.int32)
        for k in ids:
            cv2.fillConvexPoly(I, pts[k], int(k), shift=3)
        return I, tri

    def edge_points(self, T_cam_g, K, size, scale=0.5, crease_deg=40.0, dz=0.0015, border=3, max_pts=5000):
        """3D points (gripper_link frame) on the body where the image should show an edge when the body is at T_cam_g: its outline,
        one part in front of another (the nearer surface's rim), sharp folds. Points cut by the image border are left out."""
        I, tri = self.draw(T_cam_g, K, size, scale)
        h, w = I.shape
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        d = (n * tri[:, 0]).sum(1)
        ys, xs = np.mgrid[0:h, 0:w]
        ray = np.stack([(xs / scale - K[0, 2]) / K[0, 0], (ys / scale - K[1, 2]) / K[1, 1], np.ones_like(xs, float)], -1)
        on = I >= 0
        Z = np.full((h, w), np.inf)
        den = (n[I[on]] * ray[on]).sum(1)
        Z[on] = d[I[on]] / np.where(np.abs(den) > 1e-9, den, 1e-9)
        N = np.zeros((h, w, 3))
        N[on] = n[I[on]]
        edge = np.zeros((h, w), bool)
        for dy, dx in ((0, 1), (1, 0)):
            a, b = (slice(0, h - dy), slice(0, w - dx)), (slice(dy, h), slice(dx, w))
            za, zb, oa, ob = Z[a], Z[b], on[a], on[b]
            sil_a, sil_b = oa & ~ob, ob & ~oa                          # outline: the body's pixel
            both = oa & ob
            zf = np.where(both, za - zb, 0.0)
            jump = both & (np.abs(zf) > np.maximum(dz, 0.03 * np.where(both, np.minimum(za, zb), 1.0)))
            fold = both & ~jump & ((N[a] * N[b]).sum(-1) < np.cos(np.radians(crease_deg)))
            ea = sil_a | (jump & (za < zb)) | fold
            eb = sil_b | (jump & (zb < za))
            edge[a] |= ea
            edge[b] |= eb
        edge[:border] = edge[-border:] = False
        edge[:, :border] = edge[:, -border:] = False
        yy, xx = np.nonzero(edge)
        if len(yy) > max_pts:
            sel = np.random.default_rng(0).choice(len(yy), max_pts, replace=False)
            yy, xx = yy[sel], xx[sel]
        Xc = ray[yy, xx] * Z[yy, xx, None]
        Ti = np.linalg.inv(T_cam_g)
        return Xc @ Ti[:3, :3].T + Ti[:3, 3]

    def mask(self, T_cam_g, K, size, scale=1.0):
        return (self.draw(T_cam_g, K, size, scale)[0] >= 0).astype(np.uint8) * 255


def project(X_g, T_cam_g, K, scale=1.0):
    P = X_g @ T_cam_g[:3, :3].T + T_cam_g[:3, 3]
    z = np.maximum(P[:, 2], 1e-6)
    return np.c_[K[0, 0] * P[:, 0] / z + K[0, 2], K[1, 1] * P[:, 1] / z + K[1, 2]] * scale


def outline(mask, border=3):
    """Outline pixels (x, y) of a silhouette mask, without those on the image border (figures)."""
    cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cs = [c.reshape(-1, 2) for c in cs if len(c) >= 30]
    if not cs:
        return np.zeros((0, 2))
    p = np.vstack(cs)
    h, w = mask.shape
    return p[(p[:, 0] >= border) & (p[:, 0] < w - border) & (p[:, 1] >= border) & (p[:, 1] < h - border)].astype(float)


class JawCal:
    """Accumulates the gradient size over frames and fits the camera<-gripper transform. scale: the working resolution."""

    def __init__(self, mesh, K, size, scale=0.5, trunc_px=14.0, min_frames=4, quantile=0.25, edge_min=2.0, colour_std=10.0, max_frames=16):
        self.mesh, self.K, self.size, self.scale = mesh, np.asarray(K, float), size, scale
        self.trunc, self.min_frames, self.q, self.edge_min = trunc_px, min_frames, quantile, edge_min
        self.colour_std, self.max_frames = colour_std, max_frames
        self.grads, self.imgs, self.cams = [], [], []

    @property
    def n(self):
        return len(self.grads)

    def grad(self, img):
        """-> (gradient size, grey levels per pixel at the working scale, the largest over the colour channels; the smoothed image)."""
        g = img if self.scale == 1.0 else cv2.resize(img, None, fx=self.scale, fy=self.scale, interpolation=cv2.INTER_AREA)
        g = cv2.GaussianBlur(g.astype(np.float32), (0, 0), 1.0)
        gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3, scale=0.125)
        gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3, scale=0.125)
        m = np.sqrt(gx * gx + gy * gy)
        return (m.max(-1) if m.ndim == 3 else m), g

    def add(self, img, T_B_cam=None, min_move=0.008):
        """Add a frame. T_B_cam (the measured camera pose): a frame closer than min_move to one already added is skipped (the same
        view adds no evidence of what is static). -> True if added."""
        if T_B_cam is not None:
            c = np.asarray(T_B_cam)[:3, 3]
            if any(np.linalg.norm(c - c0) < min_move for c0 in self.cams):
                return False
            self.cams.append(c.copy())
        m, g = self.grad(img)
        self.grads.append(m.astype(np.float16))
        self.imgs.append(np.clip(g, 0, 255).astype(np.uint8))
        if len(self.grads) > self.max_frames:                  # keep the newest
            self.grads.pop(0)
            self.imgs.pop(0)
        return True

    def without(self, i):
        """A copy without frame i (the jackknife: a fit that moves when one frame is left out is not decided by the frames)."""
        c = JawCal(self.mesh, self.K, self.size, self.scale, self.trunc, max(self.min_frames - 1, 2), self.q, self.edge_min,
                   self.colour_std, self.max_frames)
        c.grads = [g for j, g in enumerate(self.grads) if j != i]
        c.imgs = [g for j, g in enumerate(self.imgs) if j != i]
        return c

    def static_strength(self, T_cam_g0=None):
        """Per pixel, the low quantile over the frames of the gradient size (large only where an edge is there in nearly all), set to
        zero unless some pixel within 3 px keeps its colour over the frames: within colour_std grey levels of its median, in every
        channel, in at least 70% of them (the jaw's shading changes a little with the height over the board; the board, the table
        and the pieces sweep past). T_cam_g0 (the calibrated camera<-gripper): the frames are first brought to one exposure by their
        median brightness inside the jaw's calibrated outline, shrunk by 6 px (a camera's auto exposure moves between the looks)."""
        G = np.stack(self.grads).astype(np.float32)
        k = int(np.floor(self.q * (len(G) - 1) + 1e-9))
        I = np.stack(self.imgs).astype(np.float32)
        if T_cam_g0 is not None:
            m = cv2.erode(self.mesh.mask(T_cam_g0, self.K, self.size, self.scale), np.ones((13, 13), np.uint8)) > 0
            if m.sum() > 500:
                lv = np.array([float(np.median(f[m])) for f in I])
                gain = np.clip(float(np.median(lv)) / np.maximum(lv, 1.0), 0.5, 2.0)
                G = G * gain[:, None, None]
                I = np.minimum(I * gain.reshape((-1,) + (1,) * (I.ndim - 1)), 255.0)
        S = np.partition(G, k, axis=0)[k]
        dev = np.abs(I - np.median(I, axis=0))
        dev = dev.max(-1) if dev.ndim == 4 else dev
        calm = ((dev < self.colour_std).mean(0) >= 0.7).astype(np.uint8)
        calm = cv2.dilate(calm, np.ones((7, 7), np.uint8)) > 0
        return np.where(calm, S, 0.0).astype(np.float32)

    def fit(self, T_cam_g0, max_deg=4.0, max_mm=8.0, starts=1):
        """Fit from the calibrated T_cam_g0 (gripper_link in the camera frame).
        starts: 1 = the coarse search is over image shifts (camera rotations) only; 2 = also over camera translations, both are
        refined and the one with more of its edge points on a static edge is kept. (The jaw spans depths from 40 to 90 mm: under a
        camera translation its near parts move twice as far in the image as its far parts, which no image shift matches. Offline,
        calibrations 6 mm off: 52 of 72 fits within 1.5 mm with 1.)
        -> dict(ok, T (the fit if ok, else T_cam_g0), T_fit, on0 / on: share of the model's edge points on a static edge before / after,
        x (deg, mm: the correction, applied in the camera frame), n)."""
        from scipy.optimize import minimize
        if self.n < self.min_frames:
            return {"ok": False, "why": f"{self.n} frames", "T": T_cam_g0}
        S = self.static_strength(T_cam_g0)
        st = S > self.edge_min
        h, w = S.shape
        dt = np.minimum(cv2.distanceTransform((~st).astype(np.uint8), cv2.DIST_L2, 3), self.trunc)
        Sb = np.minimum(cv2.GaussianBlur(S, (0, 0), 1.0), 4 * self.edge_min)

        def T_of(x, T0):
            D = np.eye(4)
            D[:3, :3], D[:3, 3] = rodrigues(np.radians(x[:3])), np.asarray(x[3:6]) / 1000
            return D @ T0

        def sample(img, p, fill):
            x, y = p[:, 0], p[:, 1]
            ok = (x >= 0) & (x < w - 1) & (y >= 0) & (y < h - 1)
            out = np.full(len(p), fill, np.float32)
            if not ok.any():
                return out
            out[ok] = cv2.remap(img, x[ok].astype(np.float32)[None], y[ok].astype(np.float32)[None], cv2.INTER_LINEAR)[0]
            return out

        lim = np.r_[[max_deg] * 3, [max_mm] * 3]
        T0, x_tot = T_cam_g0, np.zeros(6)
        E = self.mesh.edge_points(T0, self.K, self.size, self.scale)
        if len(E) < 200:
            return {"ok": False, "why": f"{len(E)} model edge points in view", "T": T_cam_g0}
        on0 = float((sample(dt, project(E, T0, self.K, self.scale), self.trunc) < 1.5).mean())
        E0 = E
        f0 = lambda x: float(sample(dt, project(E0, T_of(x, T0), self.K, self.scale), self.trunc).mean())                  # noqa: E731
        fpx = self.K[0, 0] * self.scale
        # coarse: the image shift (a camera rotation about x / y moves the whole image), on a grid
        best, x_r = f0(np.zeros(6)), np.zeros(6)
        for dx in np.arange(-60, 61, 4.0):
            for dy in np.arange(-60, 61, 4.0):
                xc = np.r_[np.degrees(dy / fpx), -np.degrees(dx / fpx), 0, 0, 0, 0]
                if np.abs(xc[:2]).max() > max_deg:
                    continue
                c = f0(xc)
                if c < best:
                    best, x_r = c, xc
        x_starts = [x_r]
        if starts > 1:
            best, x_t = f0(np.zeros(6)), np.zeros(6)
            for tz in (-6.0, -3.0, 0.0, 3.0, 6.0):
                for tx in np.arange(-9.0, 9.1, 1.5):
                    for ty in np.arange(-9.0, 9.1, 1.5):
                        if max(abs(tx), abs(ty), abs(tz)) > max_mm:
                            continue
                        xc = np.r_[0, 0, 0, tx, ty, tz]
                        c = f0(xc)
                        if c < best:
                            best, x_t = c, xc
            if np.abs(x_t - x_r).max() > 1e-9:
                x_starts.append(x_t)
        pen = lambda x: 10.0 * float(np.sum(np.maximum(np.abs(x) - lim, 0.0)))                                            # noqa: E731
        cands = []
        for x_start in x_starts:
            T, E = T0, E0
            for it in range(2):                                           # the edge points are drawn again from the first fit
                f_dt = lambda x: float(sample(dt, project(E, T_of(x, T), self.K, self.scale), self.trunc).mean())         # noqa: E731
                f_s = lambda x: -float(sample(Sb, project(E, T_of(x, T), self.K, self.scale), 0.0).mean())                # noqa: E731
                x = x_start.copy() if it == 0 else np.zeros(6)            # then every axis
                x = minimize(lambda x: f_dt(x) + pen(x), x, method="Powell",
                             options={"xtol": 0.01, "ftol": 1e-5, "maxfev": 3000, "direc": np.diag(np.r_[[0.3] * 3, [1.0] * 3])}).x
                x = minimize(lambda x: f_s(x) + pen(x), x, method="Powell",
                             options={"xtol": 0.005, "ftol": 1e-6, "maxfev": 3000, "direc": np.diag(np.r_[[0.05] * 3, [0.15] * 3])}).x
                T = T_of(x, T)
                E = self.mesh.edge_points(T, self.K, self.size, self.scale)
                if len(E) < 200:
                    break
            if len(E) >= 200:
                cands.append((float((sample(dt, project(E, T, self.K, self.scale), self.trunc) < 1.5).mean()), T, E))
        if not cands:
            return {"ok": False, "why": "the fit left the view", "T": T_cam_g0}
        _, T, E = max(cands, key=lambda c: c[0])
        d = sample(dt, project(E, T, self.K, self.scale), self.trunc)
        on = float((d < 1.5).mean())
        D = T @ np.linalg.inv(T_cam_g0)
        x_tot = np.r_[np.degrees(cv2.Rodrigues(D[:3, :3])[0].ravel()), D[:3, 3] * 1000]
        ok = bool(on > 0.55 and np.abs(x_tot[:3]).max() <= max_deg and np.abs(x_tot[3:]).max() <= max_mm)
        return {"ok": ok, "T": T if ok else T_cam_g0, "T_fit": T, "on0": round(on0, 3), "on": round(on, 3), "x": np.round(x_tot, 3).tolist(),
                "n": self.n, "pts": len(E)}


if __name__ == "__main__":
    # python jaw_cal.py export SO101_XML OUT.npz : the fixed gripper body's mesh (gripper_link frame) and the TCP site, for run_real.py --jaw-mesh
    import os
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from arm_long import LongArm
    from grasp_world import JawWorld
    if len(sys.argv) != 4 or sys.argv[1] != "export":
        sys.exit("usage: python jaw_cal.py export SO101_XML OUT.npz")
    arm = LongArm()
    mesh = JawMesh.from_world(JawWorld(sys.argv[2], arm.T_g_tcp, []))
    mesh.save(sys.argv[3], arm.T_g_tcp)
    print(f"{len(mesh.V)} vertices, {len(mesh.F)} triangles -> {sys.argv[3]}")
