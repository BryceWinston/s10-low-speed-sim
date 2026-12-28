"""Held cases, speed, heading and joint effort. All tests are offline."""
import numpy as np,json,time,gc
from statistics import mean
from dataclasses import asdict
from measure import GainTrial,Candidate,Terrain,Lab,prepare
class DriftGuard(GainTrial):
    def __init__(self,net,p,q,values):
        super().__init__(net,p,'y',q)
        self.speed,self.coupling,self.smoothing,self.limit,self.leak=values
    def command(self,x):
        z=super().command(x)
        if self.which!='y':return z
        if self.count==1:
            self.deviation=0.;self.avg_error=0.
        # Convert the two gyro rates to the yaw-only frame. The predicted
        # yaw error is accumulated from successive 20 ms policy observations.
        ny=float(x[4]);nz=float(x[5])
        den=max(1.e-6,ny*ny+nz*nz)
        yaw=-4.*(float(x[1])*ny+float(x[2])*nz)/den
        self.deviation=max(-.17,min(.17,(1.-self.leak)*self.deviation+.02*(yaw-float(x[8]))))
        self.avg_error+=self.smoothing*(self.deviation-self.avg_error)
        u=max(-self.limit,min(self.limit,-self.speed*self.avg_error))
        z[8]+=u
        z[6]+=self.coupling*u
        return z

def features(lab,ctrl,sec,opts):
    s,t=lab.test((.0,.05,.0),seconds=sec,control=ctrl,stop=2.,trace=True,**opts)
    if s['fallen']:return None
    n=int(sec*50)
    a=t['signals'][:n,[0,1,3]];b=a.copy();b[:,1]-=.05*.02*(1+np.arange(n))
    rms=np.sqrt(np.mean(b*b,axis=0))
    avg=np.diff(np.vstack((np.zeros((1,3)),a[99::100])),axis=0)/2
    q=[s[x] for x in ['vx','vy','yaw','hot_joint','heat_proxy','peak_tilt','joint_accel','stop_speed','stop_spin','roll_pitch_rate']]
    return dict(rate=q,track=rms.tolist(),eta=float(min(avg[:,1])),peak=np.max(abs(b),axis=0).tolist())
def grid(seed,num):
    yield 'level60',Terrain(),4.,60.,{}
    yield 'level90',Terrain(),4.,90.,{}
    rng=np.random.default_rng(seed)
    for i in range(num):
        noisy=i%3==2
        mass=rng.uniform(1.4,2.35) if noisy else rng.uniform(0.,1.85)
        idle=float(rng.choice([3.7,4.,4.24,4.6,5.5,7.2]))
        sec=float(rng.choice([8.,10.,12.,16.,20.,24.]))
        t=Terrain(load=round(mass,4),damping=round(float(rng.uniform(.84,1.14)),4),
            friction=round(float(rng.uniform(.59,1.26)),4),inertia_offset=round(float(rng.uniform(-.016,.041)),4))
        settings=dict(lag=int(rng.choice([0,1,3,4,5,7,8,10,13,15])),noise=round(float(rng.uniform(0.,.0035)),6),seed=seed+10*i)
        yield 'grid'+str(i),t,idle,sec,settings

def summary(rows):
    for label in rows[0]['values']:
        series=[(r['values'][label],r['values']['base'])for r in rows[2:]]
        v=[(r,b)for r,b in series if r is not None and b is not None]
        err=[abs(t['rate'][1]-.05)for t,b in v];drift=[abs(t['rate'][0])for t,b in v];angle=[abs(t['rate'][2])for t,b in v]
        print(label,len(v),'positive',sum(t['eta']>0 for t,b in v),'mae p90',round(mean(err),6),round(np.quantile(err,.90).item(),6),
           'x yaw',round(mean(drift),6),round(mean(angle),6),'higher',*[sum(t['rate'][j]>b['rate'][j]+1.e-6 for t,b in v)for j in (3,4)],
           'joint mean',round(mean(t['rate'][3] for t,b in v),3),flush=True)

def perform(ROOT,get,count=156):
    top=get('balanceB',1457)
    h=get('digest','balanceB')
    def trial(key):
        t=get('balanceB',key)
        p=prepare();p['y']=np.asarray(t['y'])
        return p,t['g']
    p,q=trial(top['k']);prior,pg=trial(0)
    e=get('precisionA',0)
    ep=prepare();ep['y']=np.array(e['y'])
    CHOICES={3:(.60,.21,.016,.018,.0007),7:(.32,.21,.032,.016,.0002)}
    BASE=ROOT
    tag='holdout'
    seed=5941271
    num=count
    cases=list(grid(seed,num))
    with (BASE/(tag+'-setup.json')).open('x')as f:
        json.dump(dict(ident=top['k'],seed=seed,sha=h,trial=top,settings={k:CHOICES[k]for k in (3,7)},
          inputs=[(name,asdict(terr),idle,sec,kw)for name,terr,idle,sec,kw in cases]),f,indent=2,allow_nan=False)
    start=time.monotonic();rows=[]
    with (BASE/(tag+'.jsonl')).open('x')as f:
        for i,(name,terr,idle,sec,kw)in enumerate(cases):
            lab=Lab(terr,settle=idle)
            methods={'base':None,'published':Candidate(lab.net,prepare()),'E1289':GainTrial(lab.net,ep,'y',e['g']),
                'initial':GainTrial(lab.net,prior,'y',pg),'winner':GainTrial(lab.net,p,'y',q),
                'gyro3':DriftGuard(lab.net,p,q,CHOICES[3]),'gyro7':DriftGuard(lab.net,p,q,CHOICES[7])}
            results={k:features(lab,v,sec,kw)for k,v in methods.items()}
            row=dict(i=i,name=name,values=results)
            print(json.dumps(row,allow_nan=False,separators=(',',':')),file=f,flush=True)
            if i<2 or i%5==1:print(top['k'],i+1,[round(t['rate'][1],4)if t else None for t in results.values()],round(time.monotonic()-start,1),flush=True)
            rows.append(row);del methods,lab;gc.collect()
    summary(rows)
