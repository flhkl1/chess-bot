import glob, subprocess, sys, os
py="/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python"
rep="/home/andrew/berkeley/cs180/final_project/chess-bot-metrology/ik_chess/scripts/metrology_report.py"
fs=[f for f in sorted(glob.glob("ev4/*.json")) if "scene_profile" not in f]
base=[f for f in fs if ("e8," not in f) or os.path.basename(f).startswith("nw_")]
wr=[f for f in fs if "e8," in f and not os.path.basename(f).startswith("nw_")]
print(len(base),len(wr))
env=dict(os.environ,PYTHONWARNINGS="ignore",OMP_NUM_THREADS="1")
subprocess.run([py,rep,"rep_final"]+base,env=env,stdout=open("rep_final.txt","w"),stderr=subprocess.STDOUT)
open("base.list","w").write("\n".join(base)); open("wrist.list","w").write("\n".join(wr))
