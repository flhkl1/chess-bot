import trimesh, numpy as np
R="/home/andrew/.cache/claude-scratch/redesign/wt/hardware/so101_extended_print/stl/"
AX=np.array([69.2,-18.3,116.6]); ARM0=np.array([44.2,0,174.6])
old_br=trimesh.load(R+"springs/world/Rotation_Pitch_SO101_springpost_world.stl"); old_ua=trimesh.load(R+"springs/world/Upper_arm_SO101_plus140_spring_world.stl")
A=trimesh.load(R+"redesign/world/bracket_A_world.stl"); B=trimesh.load(R+"redesign/world/bracket_B_world.stl"); uaB=trimesh.load(R+"redesign/world/upper_arm_B_world.stl")
def rot(P,th):
    P=np.array(P,float); d=P-AX; c,s=np.cos(th),np.sin(th); o=P.copy(); o[:,0]=AX[0]+d[:,0]*c+d[:,2]*s; o[:,2]=AX[2]-d[:,0]*s+d[:,2]*c; return o
def run(name,br,ua,base_xyz,arm_y):
    pq=trimesh.proximity.ProximityQuery(br); uasample,_=trimesh.sample.sample_surface(ua,6000,seed=1)
    rows=[]
    for deg in (-57,-45,-30,-15,-7,0,15,30,60,75,100):
        th=np.radians(deg); arm_pin=rot([ARM0+[0,arm_y,0]],th)[0]; base=np.array(base_xyz,float)
        t=np.linspace(0,1,80); P=base+(arm_pin-base)*t[:,None]; L=np.linalg.norm(arm_pin-base); keep=(t*L>14)&((1-t)*L>14)
        d_br=-pq.signed_distance(P[keep]); ua_t=trimesh.Trimesh(rot(ua.vertices,th),ua.faces,process=False)
        d_ua=-trimesh.proximity.ProximityQuery(ua_t).signed_distance(P[keep])
        # solid-solid: sampled upper-arm surface points vs the bracket
        sd=pq.signed_distance(rot(uasample,th)); ss=float((-sd).min())
        rows.append((deg,round(L,1),round(float(d_br.min())-6,1),round(float(d_ua.min())-6,1),round(ss,1)))
    print(name,"(lift, pin dist, coil clearance to bracket, coil clearance to upper arm, min bracket-arm solid distance; mm)")
    for r in rows: print("   ",r)
run("OLD (y=-18.3)",old_br,old_ua,[-40.8,-18.3,156.6],-18.3)
run("A (y=-18.3, pin -50.8)",A,old_ua,[-50.8,-18.3,156.6],-18.3)
run("B (y=0, pin -50.8, new arm ear)",B,uaB,[-50.8,0,156.6],0.0)
