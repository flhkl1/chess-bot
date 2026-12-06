import trimesh, numpy as np
R="/home/andrew/.cache/claude-scratch/redesign/wt/hardware/so101_extended_print/stl/"
AX=np.array([69.2,-18.3,116.6])
A=trimesh.load(R+"redesign/world/bracket_A_world.stl"); B=trimesh.load(R+"redesign/world/bracket_B_world.stl"); uaB=trimesh.load(R+"redesign/world/upper_arm_B_world.stl"); old_ua=trimesh.load(R+"springs/world/Upper_arm_SO101_plus140_spring_world.stl")
def rot(P,th):
    P=np.array(P,float); d=P-AX; c,s=np.cos(th),np.sin(th); o=P.copy(); o[:,0]=AX[0]+d[:,0]*c+d[:,2]*s; o[:,2]=AX[2]-d[:,0]*s+d[:,2]*c; return o
for name,br,ua in (("A",A,old_ua),("B",B,uaB)):
    pq=trimesh.proximity.ProximityQuery(br); pts,_=trimesh.sample.sample_surface(ua,2500,seed=2)
    for deg in (-57,-55,-50,-45):
        P=rot(pts,np.radians(deg)); best=(1e9,None,None)
        for i in range(0,len(P),150):
            c,d,_=pq.on_surface(P[i:i+150]); k=int(np.argmin(d))
            if d[k]<best[0]: best=(float(d[k]),P[i+k],c[k])
        print(name,"lift",deg,"min distance %.1f mm"%best[0],"arm point (x,y,z)",np.round(best[1],1).tolist(),"bracket point",np.round(best[2],1).tolist())
