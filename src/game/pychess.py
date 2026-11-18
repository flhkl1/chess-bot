"""python-chess, imported so that it can live next to Kripner's package of the same name.

Kripner's code (third_party/vla-chess) is a package called `chess`, and setup/env.sh puts it on
PYTHONPATH, where it shadows python-chess. This module imports python-chess with those paths hidden,
then moves python-chess out of sys.modules['chess'] (under a private name) and puts back whatever was
there, so `from chess import task` keeps meaning Kripner's code. Use:  from pychess import chess
"""

import sys

_PREFIX = "_python_chess__"


def _load():
    if _PREFIX + "chess" in sys.modules:
        return sys.modules[_PREFIX + "chess"]
    saved_mods = {k: sys.modules.pop(k) for k in list(sys.modules) if k == "chess" or k.startswith("chess.")}
    saved_path = list(sys.path)
    sys.path[:] = [p for p in sys.path if "vla-chess" not in p and p not in ("", ".")]
    try:
        import chess as lib
        import chess.engine  # noqa: F401  (loaded now, while `chess` means python-chess)

        for k in [k for k in sys.modules if k == "chess" or k.startswith("chess.")]:
            sys.modules[_PREFIX + k] = sys.modules.pop(k)
    finally:
        sys.path[:] = saved_path
        sys.modules.update(saved_mods)
    assert hasattr(lib, "Board"), "imported the wrong `chess` package"
    return lib


chess = _load()
