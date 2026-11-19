import glob, subprocess, os
py="/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python"
dk="/home/andrew/berkeley/cs180/final_project/chess-bot-metrology/ik_chess/scripts/metrology_deck.py"
out="/home/andrew/berkeley/cs180/final_project/chess-bot-metrology/results/scene_metrology/feh"
base=open("base.list").read().split("\n"); wr=open("wrist.list").read().split("\n")
cal=[f for f in sorted(glob.glob("cal2/*.json")) if "scene_profile" not in f]
profs=[f for f in sorted(glob.glob("ev4/*scene_profile.json")) if "e8," not in f or os.path.basename(f).startswith("nw_")]
cmd=[py,dk,out,"--summary","rep_final/summary.json","--evals"]+base+["--cases","cases","--segcase","cases/fide_c02_walnut_25_20_1.pkl.gz","--profiles"]+profs+["--syn"]+sorted(glob.glob("syn/w*.json"))+["--wrist"]+wr+["--wrist-base"]+sorted(f for f in glob.glob("ev4/nw_*.json") if "scene_profile" not in f)
dec=[f for f in sorted(glob.glob("dec/*.json")) if "bias" not in f]
if dec: cmd+=["--decisions"]+dec
if cal: cmd+=["--cal"]+cal
env=dict(os.environ,PYTHONWARNINGS="ignore",OMP_NUM_THREADS="1")
r=subprocess.run(cmd,env=env,capture_output=True,text=True); print(r.stdout[-1500:], r.stderr[-1500:])
