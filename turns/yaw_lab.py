"""Offline yaw-only sensitivity search on a fixed SDK simulator.
Records are diagnostics, never sent to a robot or to a network service.
"""
import sys,json,os,math,time,gc
from pathlib import Path
from statistics import mean
from dataclasses import asdict
def init(source):
    global labmod,model,prep,footstats,np,limits
    sys.path.insert(0,str(source))
    os.chdir(source)
    import numpy as np
    import rig as labmod
    from controller_f import Candidate as model
    from crosscheck import prepare as prep
    from sandbox_motion import footstats
    from periodic import LO2,HI2,SIG2
    limits=LO2,HI2,SIG2
def collect(lab,p,seconds,kw,brake=1.):
    controller=model(lab.net,p)if p is not None else None
    q,d=lab.test((0.,0.,.05),seconds,control=controller,stop=brake,trace=True,**kw)
    if q['fallen']:return dict(fallen=True)
    n=round(seconds*50)
    theta=np.r_[0.,d['signals'][:n,3]]
    t=theta-np.arange(n+1)*.001
    z=lambda a:float(np.sqrt(np.mean(a*a)))
    def minrate(width):return float(np.min((theta[width:]-theta[:-width])*(50./width)))
    use=np.mean(d['torque'][:n*20]**2,axis=0)
    row={k:q[k]for k in ('fallen','vx','vy','yaw','tilt_rms','heat_proxy','hot_joint','joint_accel','roll_pitch_rate','peak_tilt','stop_spin','stop_speed','peak_tau','max_side','power_proxy')}
    f=footstats(lab,dict(poses=d['poses'][:n]))
    row.update(w1=minrate(50),w2=minrate(100),first2=theta[100]*.5,rms=z(t),peak=float(abs(t).max()),
        blocks=int((np.diff(theta[::100])<=0).sum()),pieces=n//100,
        wobble=z(d['signals'][:n,11]-.05),lateral=z(d['signals'][:n,:2]),
        ending=abs(q['stop_delta'][3]),minheight=min(f['lift']),minair=min(f['air']),
        slip=f['contact_move'],joint=use.tolist())
    return row
def loss(a,ref):
    if a['fallen'] or a['yaw']<=0:return 120.
    vx,vy,y=a['vx'],a['vy'],a['yaw']
    errors=21.*abs(y-.05)+11.*abs(vx)+13.*abs(vy)+4.*a['lateral']+6.*a['rms']+1.9*a['peak']
    variation=2.*a['roll_pitch_rate']+1.15*a['wobble']+1.4*a['tilt_rms']+.002*a['joint_accel']+2.*a['slip']
    stability=12.*max(.0,.023-a['w2'])+4.*max(.0,.006-a['w1'])+2.*max(0.,a['peak_tilt']-.09)
    heat=.0007*a['heat_proxy']+.0008*a['hot_joint']
    excess=.0
    if ref and not ref['fallen']:
        heat+=.005*max(.0,a['heat_proxy']-ref['heat_proxy'])+.015*max(0.,a['hot_joint']-ref['hot_joint'])
        excess=.007*sum(max(.0,x-y)for x,y in zip(a['joint'],ref['joint']))
    stroke=21.*max(0.,.002-a['minheight'])+1.4*max(0.,.055-a['minair'])
    return errors+variation+stability+heat+excess+stroke+1.15*a['ending']+.6*a['stop_spin']
def targets(inputs):
    return [dict(duration=6.0,settle=4.,terrain={},kw={}),
            dict(duration=5.5,settle=4.5,terrain=dict(friction=.73,load=1.3,inertia_offset=-.006),kw={'lag':4,'noise':.0006,'seed':10421}),
            {**inputs[7],'duration':6.},{**inputs[55],'duration':5.5}]
def propose(rng,x,current,step,total):
    lo,hi,dev=limits
    if step==0:return x.copy()
    if step<25:
        z=x.copy()
        z[2]=(.94,1.,1.05,.975,.89,.83)[step%6]
        if step>=7:
            decay=(.89,.80,.69)[max(0,(step-7)//6)]
            z[28:]*=decay;z[4]*=math.sqrt(decay)
        return np.clip(z,lo,hi)
    winners=sorted(current,key=lambda t:t['loss'])[:max(4,17-10*step//total)]
    def select():return np.array(winners[min(len(winners)-1, int((rng.random()**1.9)*len(winners)))]['p'])
    z=select();mode=step%13
    if mode==0:z=.6*z+.4*select()
    if mode==1:z+=rng.uniform(.02,.52)*(select()-select())
    if mode==2:z=x.copy()
    if mode in (3,4,5):
        a,b=[(0,18),(18,28),(28,54)][mode-3]
        z[a:b]*=rng.uniform(.86,1.04)
    k=rng.uniform(.02,.245)*(1.-.65*step/total)
    mask=rng.random(x.size)<rng.uniform(.05,.48)
    spread=dev.copy()
    spread[0:2]*=.50;spread[2]*=.70;spread[19:25]*=.42;spread[28:34]*=.48
    z+=mask*spread*rng.normal(size=x.size)*k
    if mode in (1,6,11)and step<total*.78:z[2]=rng.normal(.994,.014)
    z[2]=max(.75,min(1.15,z[2]))
    return np.clip(z,lo,hi)
def evaluate(recs,tag,limit,seed=210261):
    rng=np.random.default_rng(seed)
    configs=targets(recs)
    base=prep();nominal=base['r']
    cells=[];cache=None
    for setting in configs:
        lab=labmod.Lab(labmod.Terrain(**setting['terrain']),settle=setting['settle'],network=cache)
        cache=lab.net
        ref=collect(lab,None,setting['duration'],setting['kw'])
        cells.append((lab,ref,setting))
    starts=time.monotonic()
    elite=[];origin=1.e50
    with (tag/'candidates.jsonl').open('x')as f:
        for i in range(limit):
            p=propose(rng,nominal,elite,i,limit)
            trial={**base,'r':p}
            test=[];values=[]
            for k,(lab,ref,c)in enumerate(cells):
                v=collect(lab,trial,c['duration'],c['kw'])
                test.append(v)
                if not v['fallen']:v['joint']=[round(x,5)for x in v['joint']]
                values.append(loss(v,ref))
                if values[-1]>1.9*origin or values[-1]>50.:break
            val=mean(values)*.73+max(values)*.27
            if len(values)!=len(cells):val+=100.
            if i==0:origin=val
            doc=dict(i=i,p=p.tolist(),loss=val,scores=values,tests=test)
            print(json.dumps(doc,allow_nan=False,separators=(',',':')),file=f,flush=True)
            elite.append(doc)
            if len(elite)>65:elite=sorted(elite,key=lambda t:t['loss'])[:32]
            if i<2 or i%10==9:
                e=min(elite,key=lambda t:t['loss'])
                good=[v for v in e['tests']if not v['fallen']]
                print(i+1,'elapsed',round(time.monotonic()-starts,1),'best',e['i'],round(e['loss'],6),
                    'yaw rates',*[round(t['yaw'],4)for t in good],'min2',round(min((t['w2']for t in good),default=0.),5),
                    'peak roll/pitch RMS',round(max((t['roll_pitch_rate']for t in good),default=0.),5),flush=True)
                gc.collect()
if __name__=='__main__':
    source=Path(sys.argv[1]).resolve();inputs=json.loads(Path(sys.argv[2]).read_bytes())
    dst=Path(sys.argv[3]).resolve();dst.mkdir()
    init(source)
    evaluate(inputs,dst,int(sys.argv[4]),int(sys.argv[5]))
