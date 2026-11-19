#!/bin/sh
# needs ANTITIP_NPZ (dir with antitip_u140_f150.npz, made by the anti-tip branch's antitip_data.py); the sim part goes through dibs (1 CPU, 1 GB)
PY=${PY:-python}; cd "$(dirname "$0")"
{ $PY rt_spotcheck.py; $PY rt_sheet.py; $PY rt_k4k6.py | sed -n '/######## K4b/,$p'; $PY rt_geom.py; $PY rt_desk.py; } > ../../../../results/antitip_redteam/rt_log.txt 2>&1
dibs submit --cpus 1 --mem 1G --time 3m -o ../../../../results/antitip_redteam/rt_desk_sim.log -- $PY rt_desk.py --sim
$PY rt_fig.py
