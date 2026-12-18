"""Offline check of the arm-lock refusal in robot_teleop.py: a stand-in 'run' holds a temporary lock (a bash wrapper with a
Python child, like cl.sh -> run_real.py); no robot, arm or real lock is touched.

    python3 lock_offline_check.py      # prints PASS/FAIL per check and FAILS <n>; exits 1 on a failure
"""
import importlib.util, io, json, os, signal, struct, subprocess, sys, tempfile, time, types
import shutil
from pathlib import Path
LIVE = Path(__file__).resolve().parent
sys.modules["real"] = types.ModuleType("real"); sys.modules["real.paths"] = types.ModuleType("real.paths")
_chdir = os.chdir; os.chdir = lambda p: None
spec = importlib.util.spec_from_file_location("rt", LIVE / "robot_teleop.py"); rt = importlib.util.module_from_spec(spec); spec.loader.exec_module(rt)
os.chdir = _chdir
tmp = Path(tempfile.mkdtemp()); os.environ["XDG_RUNTIME_DIR"] = str(tmp)   # take_arm_lock() uses tmp/ik_long_arm.lock, not the real one
lock = tmp / "ik_long_arm.lock"
fails = 0
def check(name, ok, got=""):
    global fails; print(("PASS " if ok else "FAIL ") + name + ("" if ok else f"   got: {got}")); fails += 0 if ok else 1

run = tmp / "fake_run_real.py"
run.write_text("import os, time\nprint(os.getpid(), flush=True)\ntime.sleep(60)\n")
holder = subprocess.Popen(["bash", "-c", 'exec 9>"$1"; flock 9; "$2" "$3" pick --execute; echo ended', "_", str(lock), sys.executable, str(run)],
                          stdout=subprocess.PIPE, text=True, start_new_session=True)
try:
    child = int(holder.stdout.readline())
    check("the wrapper is its own process (bash did not exec the run)", child != holder.pid, (child, holder.pid))
    fd, lp = rt.take_arm_lock()
    check("held: take_arm_lock refuses", fd is None and lp == lock, (fd, lp))
    h = rt.arm_lock_holders(lp)
    check("held: both the wrapper and the Python run are found", {holder.pid, child} <= {x[0] for x in h}, h)
    check("held: the Python run is named first", bool(h) and h[0][:2] == (child, "fake_run_real.py pick"), h[:1])
    check("held: its running time is seconds", bool(h) and 0.0 <= h[0][2] < 30.0, h[:1])
    why = rt.arm_busy_why(lp)
    check("held: the refusal names it and says to connect again", f"fake_run_real.py pick (pid {child}" in why and "Connect again when it ends" in why, why)
    # main() end to end, in this process: its framed output captured, Teleop replaced so that reaching it fails the check
    out, reached = io.BytesIO(), []
    rt._OUT, rt.Teleop = out, (lambda a: reached.append(1) or sys.exit(99))
    sys.argv = ["robot_teleop.py", "--dry", "--no-cameras"]
    try:
        rt.main(); code = None
    except SystemExit as e:
        code = e.code
    frames, b = [], out.getvalue()
    while len(b) >= 5:
        n = struct.unpack(">I", b[1:5])[0]; frames.append((b[:1], json.loads(b[5:5 + n]))); b = b[5 + n:]
    fatal = [m for k, m in frames if k == b"S" and m.get("t") == "fatal"]
    check("main(): exit 3 before building the controller", code == 3 and not reached, (code, reached))
    check("main(): one fatal frame naming the run", len(fatal) == 1 and f"fake_run_real.py pick (pid {child}" in fatal[0]["why"], fatal)
finally:
    os.killpg(holder.pid, signal.SIGKILL); holder.wait()
for _ in range(50):                    # reaping bash does not wait for its Python child to finish exiting (and drop the lock)
    fd, lp = rt.take_arm_lock()
    if fd is not None:
        break
    time.sleep(0.1)
check("free: take_arm_lock succeeds", fd is not None, fd)
check("free: nobody else listed (this process left out)", rt.arm_lock_holders(lp) == [], rt.arm_lock_holders(lp))
if fd is not None:
    os.close(fd)
why = rt.arm_busy_why(tmp / "nobody.lock")
check("unknown holder: the general refusal", why.startswith("The arm is in use by another program (a panel job or a run).") and "Connect again" in why, why)
shutil.rmtree(tmp, ignore_errors=True)    # /tmp is RAM on these machines
print("FAILS", fails)
sys.exit(1 if fails else 0)
