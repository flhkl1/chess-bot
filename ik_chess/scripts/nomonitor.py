"""Demo videos: let the physics play out. Replace a Servo's tracking monitor (which freezes the arm and aborts the move) with a side-effect-free logger that notes the first trace frame at
which the real monitor WOULD have fired (same rule as arm.Servo._monitor). SIM ONLY: the real arm keeps its motor-protection stop. install(srv, trace) -> info dict
(fail_frame: index into the trace's frames, fail_dev_mm)."""
import numpy as np


def install(srv, tr):
    info = dict(fail_frame=None, fail_dev_mm=None, fail_tick_lag_rad=None)
    st = dict(n=0)

    def mon(q6, clear=None):
        qm = srv.q()[:5]
        qp = np.asarray(q6)[:5]
        err = float(np.abs(qm - qp).max())
        dev = float(np.linalg.norm(srv._fk_tcp(qm) - srv._fk_tcp(qp)))
        cap = srv.TCP_DEV_MAX if clear is None else max(srv.TCP_DEV_FLOOR, min(srv.TCP_DEV_MAX, float(clear) - srv.TCP_CLEAR_MARGIN))
        st["n"] = st["n"] + 1 if (err > srv.TRACK_LIMIT or dev > cap) else 0
        if st["n"] >= srv.TRACK_TICKS and info["fail_frame"] is None:
            info.update(fail_frame=len(tr.q), fail_dev_mm=round(dev * 1000, 1), fail_tick_lag_rad=round(err, 3))

    srv._monitor = mon
    return info
