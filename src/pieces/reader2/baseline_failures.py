import json,sys,os,numpy as np,cv2
sys.path.insert(0,'.')
import baseline_report as br
base=sys.argv[1]
Z=dict(np.load(base+'.npz')); meta=json.load(open(base+'.meta.json')); Z['_y']=np.array([m['y'] for m in meta])
items={x['id']:x for x in json.load(open(os.path.expanduser('~/.cache/claude-scratch/percep-model/out/items_all.json')))}
pred=br.decode_all(Z,'','lum'); Y=Z['_y']
src=np.array([m['src'] for m in meta])
T=br.softmax(Z['type']); top=T.max(-1); score=np.log(np.clip(top,1e-9,1)).sum(1)
print('log10 board score quantiles',np.percentile(score/np.log(10),[0,10,50,90,100]).round(2),'max score',np.exp(score.max()).round(3))
ex=(pred==Y).all(1)
for s in sorted(set(src)):
    m=src==s; P=pred[m]; y=Y[m]
    fp=((P>0)&(y==0)).sum(); fn=((P==0)&(y>0)).sum()
    both=(P>0)&(y>0)&(P!=y)
    ty=np.where(P<=6,P,P-6)!=np.where(y<=6,y,y-6)
    side=both&~ty; typ=both&ty
    # risk coverage: sort by score
    sc=score[m]; o=np.argsort(-sc); e=ex[m][o]
    rc={f'top{int(f*100)}%':round(100*float(e[:max(1,int(len(e)*f))].mean()),1) for f in (.1,.25,.5)}
    print(f'{s:22s} n={m.sum():4d} fp={fp} fn={fn} typeerr={typ.sum()} sideerr={side.sum()} risk-coverage exact% {rc}')
# kripner failures: what is wrong
os.makedirs('/tmp/fail',exist_ok=True)
L=" PNBRQKpnbrqk"
def draw(i):
    x=items[meta[i]['id']]; im=cv2.imread(x['path']); c=np.array(x['corners'])
    H=cv2.getPerspectiveTransform(np.float32([[0,0],[8,0],[8,8],[0,8]]),np.float32(c))
    for k in range(64):
        if pred[i,k]!=Y[i,k]:
            p=cv2.perspectiveTransform(np.float32([[[k%8+.5,k//8+.5]]]),H)[0,0]
            cv2.circle(im,tuple(int(a) for a in p),16,(0,0,255),3)
            cv2.putText(im,f'{L[Y[i,k]]}>{L[pred[i,k]]}',(int(p[0])-20,int(p[1])-18),0,0.8,(0,255,255),2)
    cv2.polylines(im,[c.astype(np.int32)],True,(0,255,0),1)
    h,w=im.shape[:2]; s=480/max(h,w)*1.0
    return cv2.resize(im,(int(w*s),int(h*s)))
for s,name in (('kripner','kr'),('rig_overhead','rig'),('fenit','fe'),('video_chessflow','cf')):
    idx=[i for i in np.where((src==s)&~ex)[0]][:8]
    if not idx: continue
    t=[draw(i) for i in idx]; H=max(a.shape[0] for a in t)
    t=[cv2.copyMakeBorder(a,0,H-a.shape[0],0,480-a.shape[1],cv2.BORDER_CONSTANT) for a in t]
    while len(t)%4: t.append(np.zeros_like(t[0]))
    cv2.imwrite(f'/tmp/fail/{name}.jpg',np.vstack([np.hstack(t[j:j+4]) for j in range(0,len(t),4)]))
# rig stratum info
for m in meta:
    if m['src']=='rig_overhead': pass
r=[(m['med'],m['rb']) for m in meta if m['src']=='rig_overhead']; print('rig med/rb',[(round(a),round(b,2)) for a,b in r][:24])
