"""Select feedback settings on a separate simulation grid."""
from paired_motion import *
from rhythm import Rhythm
from sandbox_motion import spline,static
from motion_adapter import choose
from odometry import estimate
from pathlib import Path
import math,sys,json
class Balance(Rhythm):
    def __init__(self,net,p,gains=None,brake=0):
        super().__init__(net,p,gains)
        self.brake=brake;self.retreat=None
        self.last=np.zeros(3,dtype=np.float32)
    def __call__(self,obs):
        if self.brake and self.which in self.p and choose(obs[6:9])=='stop':
            self.retreat=self.prim
        raw=super().__call__(obs)
        if self.brake and self.which=='hold' and self.retreat is not None:
            ticks=self.brake
            if self.count<ticks:
                t=self.count/ticks
                x=obs.copy();x[6:9]=self.last
                phase=self.retreat(x)
                w=spline(t)
                raw=(1-w)*phase+w*self.roll(x,True)
            else:
                raw=self.roll(obs,True)
                self.retreat=None;self.soft=0
        elif self.which!='hold':
            self.last=obs[6:9].copy();self.retreat=None
        return raw
def settings():
    source=[json.loads(k) for k in Path('stride1.jsonl').read_text().splitlines()]
    v={k:source[k]['p'] for k in (31,29,48,32,17,3,46,8,37)}
    v.update({91:[.03,.28,.11,.84,1.12,1.,1.36,.005],92:[.065,.19,.14,.8,1.2,1.,1.45,.006],93:[.018,.23,.08,.86,.95,1.02,1.65,.009],94:[.03,.21,.10,.8,.9,1.26,1.75,.011],95:[.021,.31,.145,1.,1.,1.25,1.67,.015]})
    return v
def reward(lab,params,mode,axis,secs,settings):
    p=Balance(lab.net,params,settings,mode)
    output,d=lab.test(vector(axis),seconds=secs,control=p,stop=2.5,trace=True)
    if output['fallen']:return 100.,output
    n=int(secs*50)
    t=d['signals'][:n];r=t[:,3];xy=t[:,:2]
    cmd=np.array(vector(axis))
    residual=t[:,[0,1,3]]-cmd[None,:]*(np.arange(1,n+1)*.02)[:,None]
    path=np.sqrt(np.mean(residual**2,axis=0));u=d['signals'][n:,:4]-d['signals'][n-1,:4]
    coast=np.max(abs(u[:,[0,1,3]]),axis=0)
    output['path_rms']=path.tolist();output['max_coast']=coast.tolist()
    output['overshoot']=np.max(np.abs(residual),axis=0).tolist()
    end=np.abs(residual[-1])/secs
    err=(path*[2,4,2]).sum()+(end*[10,12,9]).sum()+.2*(coast*[3.,4.,3.]).sum()
    return float(err),output
def grid(run):
    p=read_coefficients('trialD.json')
    cases=[(Terrain(),10.),(Terrain(),17.),(Terrain(friction=.86),8.),(Terrain(friction=1.16),8.),(Terrain(load=1.),8.),(Terrain(inertia_offset=0.),8.)]
    labs=[Lab(q)for q,n in cases]
    with Path(run+'.jsonl').open('x')as f:
        for k,g in settings().items():
            q=[];records=[]
            for lab,(_,n)in zip(labs,cases):
                s,z=reward(lab,p,0,'y',n,{'y':g})
                q.append(s);records.append(z)
            score=.5*(q[0]+q[1])+.34*sum(q[2:])+.39*max(q)
            print(json.dumps(dict(idx=k,gain=g,scores=q,runs=records,cost=score)),file=f,flush=True)
            print(k,round(score,4),np.round(q,3),flush=True)
def stops(run):
    p=read_coefficients('trialD.json')
    lab=Lab()
    with Path(run+'.jsonl').open('x')as f:
        for axis in ('y','yn','r','rn'):
            for mode in (0,7,11,14,17,20,26,30,36):
                out=[]
                for n in (2.6,3.,3.3,3.6,4.2,5.,5.5):
                    _,z=reward(lab,p,mode,axis,n,{})
                    out.append(z)
                q=[r['max_coast']for r in out]
                print(json.dumps(dict(axis=axis,brake=mode,runs=out)),file=f,flush=True)
                print(axis,mode,np.round(np.mean(q,axis=0),4),np.round(np.max(q,axis=0),4),flush=True)
if __name__=='__main__':(grid if sys.argv[1]=='grid' else stops)(sys.argv[2])
