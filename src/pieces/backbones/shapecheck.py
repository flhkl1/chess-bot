"""Shape/forward check of every zoo trunk with RANDOM init (no weights downloaded): python src/pieces/backbones/shapecheck.py"""
import sys,torch
sys.path.insert(0,'src/pieces/backbones')
from bbnets import *
for n in ZOO:
    try:
        m=BackboneNet(n,pretrained=False)
        p=sum(x.numel() for x in m.bb.parameters())/1e6
        c=torch.rand(1,3,640,640); nad=torch.tensor([[320.,1e4,40.]])
        o=m(c*4-2,nad,sq=torch.randint(0,64,(1,3)))
        print(n,m.in_hw,f"{p:.0f}M",tuple(o['type'].shape),flush=True)
    except Exception as e: print(n,'ERR',repr(e)[:200],flush=True)
