"""#556: the CI numerics pins work. On GitHub (setup-ci exports NPY_DISABLE_CPU_FEATURES and OPENBLAS_CORETYPE) the digests of numpy / scipy primitives whose AVX-512 and SkylakeX paths differ in the last bits are the same on every runner,
AVX2-only or AVX-512. The golden values were measured on AMD EPYC 7763 (AVX2) with numpy 2.2.6 / scipy 1.18.1 (ci/requirements-ci.txt) and are only checked on GitHub: a different numpy, OpenBLAS or machine gives other digests."""
import hashlib
import os

import numpy as np
import pytest

GOLDEN = dict(sin="6f8dbda6d4d5", cos="e22bc14d1838", exp="ba75fd853cdc", log="b3dc621fa304", arctan2="0d0d8833b84d", tanh="84c2f3a57b9b", pow="fd492bc1dce2", sqrt="73a4cbc610f8", arccos="9866a1179112",
              dot="bbae84f3163c", sum="359500171ce9", matmul="745b403a882c", solve="d263e323fd64", svd="1a1022be202e", pinv="7769314fd4a1", inv="e140ba4b1b6b", scipy_lstsq="c8ff73164c2c")


def _h(a):
    return hashlib.sha256(np.ascontiguousarray(a, dtype=np.float64).tobytes()).hexdigest()[:12]


def digests():
    import scipy.linalg
    rng = np.random.default_rng(0)
    x = rng.uniform(-10, 10, 100003)
    y = rng.uniform(-10, 10, 100003)
    A = rng.uniform(-1, 1, (60, 60))
    B = rng.uniform(-1, 1, (60, 60))
    return {
        "sin": _h(np.sin(x)), "cos": _h(np.cos(x)), "exp": _h(np.exp(x / 5)), "log": _h(np.log(np.abs(x) + 1)),
        "arctan2": _h(np.arctan2(x, y)), "tanh": _h(np.tanh(x)), "pow": _h(np.abs(x) ** 1.7), "sqrt": _h(np.sqrt(np.abs(x))),
        "arccos": _h(np.arccos(np.clip(x / 10, -1, 1))), "dot": _h(x @ y), "sum": _h(np.array([x.sum(), (x * y).sum()])),
        "matmul": _h(A @ B), "solve": _h(np.linalg.solve(A + 5 * np.eye(60), B)), "svd": _h(np.linalg.svd(A, compute_uv=False)),
        "pinv": _h(np.linalg.pinv(A[:5])), "inv": _h(np.linalg.inv(A + 5 * np.eye(60))),
        "scipy_lstsq": _h(scipy.linalg.lstsq(A[:, :6], B[:, 0])[0]),
    }


@pytest.mark.skipif(os.environ.get("GITHUB_ACTIONS") != "true", reason="golden digests are for the pinned GitHub environment only")
def test_pinned_numerics_digests_are_the_same_on_every_github_runner():
    assert os.environ.get("OPENBLAS_CORETYPE") == "Haswell" and "AVX512F" in os.environ.get("NPY_DISABLE_CPU_FEATURES", ""), "the numerics pins of .github/actions/setup-ci are missing from this job's environment"
    got = digests()
    bad = {k: (got[k], GOLDEN[k]) for k in GOLDEN if got[k] != GOLDEN[k]}
    assert not bad, f"numerics differ from the golden digests (got, golden): {bad}. Different CPU path, numpy/scipy/OpenBLAS version, or the pins are not effective"
