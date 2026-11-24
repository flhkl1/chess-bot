"""Property-test harness for the IK chess simulator (issue #167 item 8).

    from simtest import gen_case, run_case, invariant, Violation

    case = gen_case(seed=3)                       # randomized legal position, move, piece set, scatter, placement
    res = run_case(case)                          # plays the move in a fresh world, records the executed stream
    assert not res.violations, res.violations     # invariants checked on that stream

Plug in your own check with `@invariant("name")`: a function `(trace, ctx) -> list[Violation]` (see invariants.py).
Add a case generator by passing `gen_case(seed, **overrides)` or building a `Case` by hand. See simtest/README.md.
"""
from .cases import Case, gen_case, random_position  # noqa: F401
from .invariants import INVARIANTS, Violation, invariant  # noqa: F401
from .runner import CaseResult, run_case  # noqa: F401
from .trace import StreamTrace  # noqa: F401
