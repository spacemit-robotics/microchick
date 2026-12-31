"""START right after an e-stop is ignored (config.ESTOP_LOCK_S: a START that was already on its way - a
page's hold timer, a second finger - switched the motors on after the e-stop). Simulator, skeleton build.
python tests/cases/test_estop.py"""
import os
import sys

from microchick.paths import ROOT

from microchick.control import config as C
from microchick.control import controller as control
from microchick.simulation import checks as T
from microchick.policy import spec

PAD = T.PAD
FAILS = []


def check(ok, what):
    print("  %-4s %s" % ("ok" if ok else "FAIL", what))
    if not ok:
        FAILS.append(what)


def run(script, t_end):
    """script: (t, key name) presses -> {t: (state, motors on)} at the times asked for in `look`."""
    r = T.Rig(spec.NpPolicy(os.path.join(ROOT, "models/v9a/policy.npz")), build="skeleton")
    for t, k in script:
        r.at(t, lambda k=k: r.pad.press(PAD[k]))
    seen = []
    tick = r.on_tick

    def on_tick(c):
        tick(c)
        seen.append((r.clock(), c.state, len(r.motors_on())))
    r.on_tick = on_tick
    r.run(t_end)
    said = [str(x) for x in r.out]
    return (lambda t: min(seen, key=lambda x: abs(x[0] - t))[1:]), said


def main():
    lock = C.ESTOP_LOCK_S
    print("== e-stop in IDLE, START %.1f s later, START again %.1f s after the e-stop" % (0.4, lock + 0.2))
    at, said = run([(0.3, "estop"), (0.7, "start"), (0.3 + lock + 0.2, "start")], 0.3 + lock + 0.8)
    check(
        at(0.3 + lock + 0.1) == (control.IDLE, 0) and any("START ignored: e-stop" in x for x in said),
        "START 0.4 s after the e-stop: still IDLE, motors off, and it says why (%s)"
        % [x[-60:] for x in said if "START" in x][:1],
    )
    check(at(0.3 + lock + 0.7) == (control.HOLD, 4), "START %.1f s after it: HOLD, 4 motors on" % (lock + 0.2))
    print("== HOLD, e-stop, START 0.7 s later (the damping is over by then)")
    at, said = run([(0.3, "start"), (1.0, "estop"), (1.7, "start"), (1.0 + lock + 0.3, "start")], 1.0 + lock + 0.9)
    check(at(0.9) == (control.HOLD, 4), "START: HOLD, 4 motors on")
    check(at(1.0 + C.DAMP_S + 0.15)[0] == control.IDLE, "e-stop: IDLE after the damping")
    check(at(1.0 + lock + 0.2) == (control.IDLE, 0), "START 0.7 s after the e-stop: still IDLE, motors off")
    check(at(1.0 + lock + 0.8) == (control.HOLD, 4), "START %.1f s after it: HOLD again" % (lock + 0.3))
    if FAILS:
        print("ESTOP FAILED: %d" % len(FAILS))
        sys.exit(1)
    print(
        "ESTOP OK: START within %.1f s of an e-stop is ignored (IDLE and after HOLD), later it starts as usual" % lock
    )


if __name__ == "__main__":
    main()
