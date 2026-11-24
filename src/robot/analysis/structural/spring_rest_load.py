"""Spring force and shoulder/elbow servo torque at named poses (rest pose, READY, far, lift 0/60/-57) for k 0.302/0.33/0.37 N/mm (issue #136): the PARKED rest pose carries 9-10 N of permanent spring force.  STRUCT_PLA_MASSES=1 python spring_rest_load.py"""
import sys, numpy as np
sys.argv=['x']
import cases as C
from loads import State, SPRING, spring_for, evaluate
c=C.Ctx((140,150)); sp0=spring_for((140,150))
poses={"rest pose (rest-pose agent PR70) q=[-110,14,87,-83]":dict(shoulder_pan=np.radians(-110),shoulder_lift=np.radians(14),elbow_flex=np.radians(87),wrist_flex=np.radians(-83)),
       "READY pose (shoulder -39)":dict(shoulder_lift=np.radians(-39)),
       "far static pose":C.far_pose((140,150))[1],
       "shoulder +60":dict(shoulder_lift=np.radians(60)),"shoulder 0":dict(shoulder_lift=0.0),"shoulder -57":dict(shoulder_lift=np.radians(-57))}
for k,L0 in ((0.302,70.0),(0.37,73.8),(0.33,73.8)):
    print('k',k,'L0',L0)
    for n,q in poses.items():
        o=evaluate(c.m,c.d,State(q=q,spring=True),dict(sp0,k=k,L0=L0)); print('  %-55s spring %5.1f N  shoulder tau %+.2f elbow %+.2f'%(n,o['spring_force_N'],o['servo_torque']['shoulder_lift'],o['servo_torque']['elbow_flex']))
