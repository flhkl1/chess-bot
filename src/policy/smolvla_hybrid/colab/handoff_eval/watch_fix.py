import time, os, subprocess
from google.colab import runtime

dl = time.time() + 5 * 3600
done = lambda: os.path.exists("/content/fix_stage") and any(w in open("/content/fix_stage").read() for w in ("ALL_DONE", "FAIL"))
while time.time() < dl and not done():
    time.sleep(30)
print("finished" if done() else "deadline", time.ctime(), flush=True)
time.sleep(1200)
if os.path.isdir("/content/drive/MyDrive"):
    O = "/content/drive/MyDrive/vla-chess-results/handoff_fix"
    subprocess.run(f"mkdir -p {O}; cp -r /content/fixev/. {O}/; cp /content/fix_stage /content/fix.out {O}/", shell=True)
    from google.colab import drive
    drive.flush_and_unmount()
print("unassigning", time.ctime(), flush=True)
runtime.unassign()
