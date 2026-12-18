"""Test stand-in for robot_teleop.py (cdp_refused.mjs): refuses at once, as when another program holds the arm. Touches no hardware."""
import json, struct, sys
def emit(o):
    b = json.dumps(o, separators=(",", ":")).encode()      # compact, like robot_teleop.send: the bridge matches the prefix
    sys.stdout.buffer.write(b"S" + struct.pack(">I", len(b)) + b)
    sys.stdout.buffer.flush()
emit({"t": "log", "msg": "teleop: The arm is in use by another program: fake_run_real.py pick (pid 1, running 5 s). (bridge test)"})
emit({"t": "fatal", "why": "The arm is in use by another program: fake_run_real.py pick (pid 1, running 5 s). Connect again when it ends, or stop it if it is yours. (bridge test)"})
sys.exit(3)
