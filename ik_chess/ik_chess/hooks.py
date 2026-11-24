"""Weak per-tick hooks. A world's clock hooks and the servo's `exec_check` live as long as the world; a bound method registered there keeps its whole object alive (a Motion with its model copy, about 50-100 MB, a Player
with its Skills) AND keeps running on every physics tick. `add_weak_hook` registers a wrapper that holds only a weak reference: when the owner is collected the wrapper becomes a no-op marked `dead()` and is pruned
at the next registration (never mid-iteration: the tick loop iterates the list)."""
from __future__ import annotations

import weakref


def add_weak_hook(hooks: list, bound_method):
    """Append a weak wrapper of `bound_method` (called as method(srv)) to `hooks`, after pruning wrappers whose owner is gone. Returns the wrapper."""
    hooks[:] = [h for h in hooks if not getattr(h, "dead", lambda: False)()]
    ref = weakref.WeakMethod(bound_method)

    def hook(srv):
        m = ref()
        if m is not None:
            m(srv)
    hook.dead = lambda: ref() is None
    hook.target = ref
    hooks.append(hook)
    return hook


def weak_check(bound_method, dead_value):
    """A callable for `srv.exec_check`-style slots: forwards to the bound method while its owner lives, else returns `dead_value(args)`."""
    ref = weakref.WeakMethod(bound_method)

    def check(*a, **k):
        m = ref()
        return m(*a, **k) if m is not None else dead_value(*a, **k)
    check.dead = lambda: ref() is None
    return check
