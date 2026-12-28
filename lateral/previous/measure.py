"""Validation workflows. Read the public policies in simulation only."""
import os,sys,json,numpy as np,time,hashlib,gc
from pathlib import Path
from statistics import mean
from dataclasses import asdict
from rig import Lab,Terrain
from crosscheck import vector,prepare
from controller_f import Candidate
from sandbox_motion import footstats



class GainTrial(Candidate):
    def __init__(self,net,params,axis,values):
        super().__init__(net,params)
        self.gains[axis]=tuple(map(float,values))


def features(lab,data,m,seconds,goal):
    if m['fallen']:return None
    n=int(round(seconds*50));steps=n*20
    cmd=np.asarray(goal,float)
    a=data['signals'];r=a[:n,[0,1,3]];t=(np.arange(n)+1)[:,None]*.02
    residual=r-t*cmd
    rate=r[-1]/seconds
    path=np.sqrt(np.mean(residual**2,axis=0))
    settling=np.max(np.abs(a[n:][:,[0,1,3]]-r[-1]),axis=0)
    torque=data['torque']**2
    sq=torque[:steps].mean(0)
    # 1 s windows advanced by 100 ms. Keep the actual sampling and phase.
    block=torque.reshape(-1,100,16).mean(axis=1)
    padded=np.vstack((np.zeros((1,16)),block.cumsum(0)))
    rolling=(padded[10:]-padded[:-10])*.1
    rms=np.sqrt(np.mean(a[:n,11]**2))
    active=np.mean(abs(data['torque'][4:steps:5]*data['velocity'][:steps//5]),axis=0)
    feet=footstats(lab,dict(poses=data['poses'][:n])) if m['joint_accel']<130 else None
    return dict(rate=rate.tolist(),target=cmd.tolist(),path=path.tolist(),settle=settling.tolist(),
        sq=sq.tolist(),peak=rolling.max(0).tolist(),omega=rms,roll=m['roll_pitch_rate'],tilt=m['tilt_rms'],top=m['peak_tilt'],
        z=m['vertical'],acc=m['joint_accel'],movement=float(active.sum()),air=min(feet['air'])if feet else 0.,
        gap=min(feet['lift'])if feet else 0.)


def design():
    return [
      (Terrain(),10.,.05,{}),
      (Terrain(inertia_offset=.028,load=.94,damping=.915,friction=.84),6.8,.05,dict(lag=3,noise=.0007,seed=81249)),
      (Terrain(inertia_offset=-.012,load=1.56,damping=1.074,friction=.62),7.8,.05,dict(lag=8,noise=.0015,seed=13528)),
      (Terrain(load=1.23,friction=1.09),7.6,.05,dict(lag=12)),
      (Terrain(inertia_offset=.035,friction=.79),7.,.05,{}),
      (Terrain(inertia_offset=.008,damping=.945,friction=1.19),6.4,.05,dict(noise=.002,seed=93387)),
      (Terrain(),6.4,.036,{}),
      (Terrain(),6.2,.065,{})]
def assess(m,ref,strict):
    x,y,w=m['rate'];t=m['target'][1]
    err=abs(y-t);drift=abs(x);turn=abs(w)
    motion=49*err+17*drift+15*turn
    if y*t<=0.:motion+=9.
    sq=np.array(m['sq']);origin=np.array(ref['sq'])
    total=sq.sum()/origin.sum();top=sq.max()/origin.max()
    rise=np.maximum(0,sq-origin)
    work=.98*top+.76*total+.63*np.max(m['peak'])/np.max(ref['peak'])+4.5*max(0,top-.94)+5.4*max(0,total-.81)
    work+=.016*rise.sum()+.023*rise.max()+.0035*m['movement']
    travel=1.45*m['roll']+1.75*m['tilt']+.006*m['acc']+3*max(0,m['top']-.069)
    quality=max(0,.0025-m['gap'])*44+max(0.,.034-m['air'])*4.
    if strict:
        motion+=99*max(0,err-.0011)+47*max(0,turn-.00135)+29*max(0,drift-.0014)
        travel+=4.2*max(0,m['roll']-.124)+.016*max(0.,m['acc']-31)
    return float(motion+work+travel+quality),[x,y,w,m['roll'],m['acc'],float(top),float(total),m['top']]


def named(root,p,q,n=64,seed=928348):
    published=prepare()
    rng=np.random.default_rng(seed)
    started=time.monotonic();all_rows=[]
    with (root/'requests.jsonl').open('x')as f:
        for i in range(n):
            terrain=Terrain(friction=round(float(rng.uniform(.64,1.19)),4),
                damping=round(float(rng.uniform(.90,1.10)),4),
                inertia_offset=round(float(rng.uniform(-.012,.031)),5),
                load=round(float(rng.uniform(0.,1.65)),5))
            duration=float(rng.choice([8.,10.,13.,16.,20.]))
            settle=float(rng.choice([3.4,4.,4.24,4.88,5.5,7.3]))
            kw=dict(noise=float(rng.choice([.0,.0004,.001,.0013,.0018,.0024])),
                    lag=int(rng.choice([0,2,4,6,9,12])),seed=seed+7*i)
            lab=Lab(terrain,settle=settle)
            for axis in ('x','y','r'):
                target=vector(axis,.05);vals={}
                for version in ('reference','published','lateral'):
                    if version=='lateral'and axis!='y':continue
                    ctrl=None if version=='reference'else Candidate(lab.net,published)if version=='published'else GainTrial(lab.net,p,'y',q)
                    measure,trace=lab.test(target,duration,control=ctrl,trace=True,stop=3.,**kw)
                    keys=('fallen','vx','vy','yaw','heat_proxy','hot_joint','roll_pitch_rate','joint_accel','peak_tilt','stop_speed','stop_spin')
                    d={k:measure[k] for k in keys}
                    d['init']=hashlib.sha256(trace['obs'][0].tobytes()).hexdigest()
                    if not d['fallen']:
                        k='xyr'.index(axis)
                        pos=trace['signals'][:int(duration*50),[0,1,3]]
                        delta=np.diff(np.vstack([np.zeros((1,3)),pos[99::100]]),axis=0)/2.
                        d['interruptions']=int(sum(v<=0 for v in delta[:,k]))
                        d['average']=float(pos[-1,k]/duration)
                        d['error']=abs(d['average']-.05)
                        d['segments']=len(delta)
                    vals[version]=d
                assert len(set(v['init']for v in vals.values()))==1
                doc=dict(k=i,axis=axis,v=vals,duration=duration,settle=settle,terrain=asdict(terrain),kw=kw)
                print(json.dumps(doc,allow_nan=False,separators=(',',':')),file=f,flush=True)
                all_rows.append(doc)
            if i%4==3:print('step',i+1,'of',n,round(time.monotonic()-started,1),flush=True)
            del lab;gc.collect()
    statistics(all_rows)
def statistics(rows):
    for x in 'xyr':
        points=[r['v']for r in rows if r['axis']==x]
        for tag in points[0]:
            d=[v[tag]for v in points]
            ok=[a for a in d if not a['fallen']]
            print(x,tag,len(d),'falls',len(d)-len(ok),'miss',sum(a['average']<=0 for a in ok),
                'mae',round(mean(q['error']for q in ok),6),
                'bad windows',sum(q['interruptions']for q in ok),'of',sum(q['segments']for q in ok),
                'above',*[sum(v[tag][k]>v['reference'][k]+1e-7 for v in points)for k in ('hot_joint','heat_proxy')])


def group(n,seed):
    rng=np.random.default_rng(seed)
    for i in range(n):
        z=float(rng.choice([.032,.048,.065,.072,.078,.079,.08,.083,.085,.09,.10,.11]))
        width=round(float(rng.uniform(.16,.34)),4)
        offset=round(float(rng.uniform(.86,1.22)),4)
        v=float(rng.choice([.47,.55,.58,.65,.65,.71,.77]))
        dur=float(rng.choice([1.,1.5,2.,2.5,3.]))
        terr=Terrain(obstacle=(offset,width,z),friction=round(float(rng.uniform(.76,1.18)),5),
                load=round(float(rng.uniform(.0,1.4)),5),damping=round(float(rng.uniform(.92,1.10)),5),
                inertia_offset=round(float(rng.uniform(-.01,.024)),5))
        options=dict(lag=int(rng.choice([0,1,3,5,7,10])),noise=round(float(rng.uniform(.0,.0022)),5),seed=seed+7*i)
        yield i,terr,v,dur,options


def count(rows):
    for label in rows[0]['tests']:
        allv=[q['tests'][label]for q in rows];base=[q['tests']['factory']for q in rows]
        print(label,len(rows),'cleared',sum(z['cleared']for z in allv),
           'falls',sum(z['fallen']for z in allv),
           'missed',sum(b['cleared']and not v['cleared']for b,v in zip(base,allv)),
           'extra',sum(not b['cleared']and v['cleared']for b,v in zip(base,allv)),
           'hot',sum(v['hot_joint']>b['hot_joint']+1.e-6 for b,v in zip(base,allv)),
           'effort',sum(v['heat_proxy']>b['heat_proxy']+1.e-6 for b,v in zip(base,allv)),
           *[round(mean(v[k]/max(1.e-8,b[k])for v,b in zip(allv,base)),4)for k in ('hot_joint','heat_proxy','joint_accel','peak_tilt')],flush=True)



def fitcheck(root,params,gains,record):
    os.environ['HEADLESS_FIT']='1'
    cases=design()
    labs={x:Lab(x)for x,_,_,_ in cases}
    values=[]
    for i,(env,sec,speed,settings) in enumerate(cases):
        lab=labs[env];cmd=vector('y',speed)
        candidates=[]
        for ctrl in [None,GainTrial(lab.net,params,'y',gains)]:
            m,z=lab.test(cmd,seconds=sec,control=ctrl,stop=1.,trace=True,**settings)
            candidates.append(features(lab,z,m,sec,cmd))
        base,adapt=candidates
        cost,obs=assess(adapt,base,i==0)
        x,y,r,w,a,one,allq,tilt=obs
        cost+=22*abs(r)+15*abs(x)+26*abs(abs(y)-speed)+9*max(0.,one-.98)
        cost+=.05*max(0.,w-.11)*100
        values.append(float(cost))
        print('fit case',i,'largest absolute metric difference',np.abs(np.subtract(obs,record['cases'][i])).max(),flush=True)
    weights=np.array([2.6,1.,1.12,1.,1.04,1.15,.68,.47])
    score=float(np.average(values,weights=weights)+.24*max(values))
    result=dict(terms=values,total=score,reported=record['score'],error=abs(record['score']-score))
    print(result)
    (root/'fitting.json').write_text(json.dumps(result,indent=2),encoding='utf8')

def approach(root,p,q):
    rows=[];base=prepare()
    with (root/'transitions.jsonl').open('x')as f:
        for i,terrain,v,duration,opts in group(122,897521):
            lab=Lab(terrain)
            test={}
            for k in ('factory','published','lateral'):
                model=None if k=='factory'else Candidate(lab.net,base)if k=='published'else GainTrial(lab.net,p,'y',q)
                cmd=lambda t:(.05,0.,0.) if t<duration else(v,0.,0.)
                m=lab.test(cmd,duration+5.,control=model,stop=3.,**opts)
                d={key:m[key]for key in ('dx','dy','turn','fallen','peak_tilt','joint_accel','hot_joint','heat_proxy','roll_pitch_rate','stop_speed')}
                a,b,h=terrain.obstacle
                d['cleared']=bool(not d['fallen']and d['dx']>a+b*.5+.46)
                test[k]=d
            assert test['published']==test['lateral']
            doc=dict(i=i,terrain=asdict(terrain),v=v,dur=duration,kw=opts,tests=test)
            print(json.dumps(doc,separators=(',',':'),allow_nan=False),file=f,flush=True)
            rows.append(doc)
            if i%8==7:print('completed',i+1,'of 122',flush=True)
            del lab;gc.collect()
    count(rows)
def compare(mode,root,old,record):
    p=prepare()
    p['y']=np.array(record['p'])
    q=record['feedback']
    if mode=='conditions':return named(root,p,q)
    if mode=='approach':return approach(root,p,q)
    if mode=='fitting':return fitcheck(root,p,q,record)
    raise ValueError('Invalid experiment')
