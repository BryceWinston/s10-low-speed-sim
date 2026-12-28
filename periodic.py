"""Paired-wheel feed-forward and observation feedback, simulation only."""
from motion_fit import *
from search_profiles import evolve
from long_motion import read
from scan import mirrored
N2=np.array([.038,.038,.035,.035,.024,.024,.02,.02,.024,.024,
             .022,.022,.037,.037,.023,.023,.026,.026,.028,.028])
SIG2=np.r_[SIGMA,1.45,1.45,.75,.75,.12,.12,N2]
LO2=np.r_[LOW,-2.8,-2.8,-1.8,-1.8,-.35,-.35,-2.1*N2]
HI2=np.r_[HIGH,2.8,2.8,1.8,1.8,.35,.35,2.1*N2]
LO2[19]=-.1;LO2[20]=-.25;HI2[19]=1.55;HI2[20]=.63
def extend(p):
    return np.r_[p,np.zeros(len(SIG2)-len(p))]
def policy(p,start,warm=29):
    assert len(p)==len(SIG2)
    base=profile(p[:28],start,1)
    t=0
    def action(obs):
        nonlocal t
        th=t*p[2]*.02*2*pi+p[18];t+=1
        s,c=sin(th),cos(th);ss,cc=2*s*c,2*c*c-1
        pred=base(obs)
        steer=p[28]*s+p[29]*c+p[30]*ss+p[31]*cc
        advance=p[32]*s+p[33]*c
        pred[12:]+=(.181*steer*side-advance)/(.081*5.)
        # Harmonic residuals on the three axis families. Coefficients are
        # expressed in radians, before the model's per-axis output scaling.
        y=p[34:]
        hip=side*(y[0]*s+y[1]*c)+front*(y[2]*s+y[3]*c)+(y[4]*ss+y[5]*cc)
        pitch=(y[6]*s+y[7]*c)+side*(y[8]*s+y[9]*c)+front*(y[10]*s+y[11]*c)
        knee=front*(y[12]*s+y[13]*c)+pair*(y[14]*s+y[15]*c)+(y[16]*s+y[17]*c)+pair*(y[18]*ss+y[19]*cc)
        pred[:12:3]+=hip/.125
        pred[1:12:3]+=pitch/.25
        pred[2:12:3]+=knee/.25
        if t<warm:
            w=spline(t/warm)
            pred=w*pred+(1-w)*start
        return pred
    return action
def evaluate2(lab,p,cmd,sec=4.25,options=None):
    out=policy(p,lab.ready[1])
    m,t=lab.test(cmd,seconds=sec,control=out,trace=True,**(options or {}))
    if m['fallen']:return dict(fallen=True,elapsed=m['elapsed'])
    m.update(footstats(lab,t))
    q=t['signals'];m['trend'],m['swing'],m['var']=window(q,p[2])
    z=q[:,[0,1,3]]-np.asarray(cmd)*np.arange(1,len(q)+1)[:,None]*.02
    m['rms_path']=np.sqrt((z**2).mean(axis=0)).tolist()
    m['max_path']=np.abs(z).max(axis=0).tolist()
    m['yaw_rate_rms']=float(np.mean((q[32:,11]-cmd[2])**2)**.5)
    m['wheel_rms']=float(np.mean(t['velocity'][:,3::4]**2)**.5)
    m['accel_rms']=float(np.mean((np.diff(t['velocity'][:,:12:4],axis=0)*200)**2)**.5)
    m['effort']=float(np.mean((np.diff(t['raw'],axis=0))**2)**.5)
    return m
def score2(m,c,stage=0):
    if m['fallen']:return 1000-m['elapsed']
    x,y,r=m['trend'];cx,cy,cr=c
    px,py,pr=m['rms_path'];mx,my,mr=m['max_path']
    drift=11*abs(x-cx)+15*abs(y-cy)+9*abs(r-cr)
    path=5.2*px+6.5*py+8.4*pr+1.3*mr+1.*mx+2.*my
    variation=m['swing'][3]*4.3+m['yaw_rate_rms']*.48+m['roll_pitch_rate']*.70+m['vertical']*2+m['tilt_rms']*1.4
    smooth=m['effort']*.55+m['joint_accel']*.001+m['contact_move']*1.5
    heat=m['heat_proxy']*.0006+max(0.,m['heat_proxy']-165)*.005+max(0.,m['hot_joint']-53)*.003
    floor=min(m['lift'])
    air=min(m['air'])
    swing=max(0.,.0036-floor)*48+max(0.,.065-air)*1.8+max(0.,max(m['air'])-.45)*1.
    return drift+path+variation+smooth+heat+swing
def search(axis,tag,steps,sigma,seed,start='first-weights'):
    lab=Lab()
    cmd=CASES[axis]
    if start.endswith('.jsonl'):p=extend(load([start[:-6]])[0]['p'])
    else:
        params=read(start)
        p=extend(params[axis]if axis!='rn' else mirrored(params['r']))
    lo,hi=LO2.copy(),HI2.copy()
    lo[2]=.65
    base=time.perf_counter()
    def rate(p,g,i):
        m=evaluate2(lab,p,cmd)
        return score2(m,cmd),m
    with Path(tag+'.jsonl').open('x')as f:
        for i,d,win,elite in evolve(rate,p,steps,sigma,seed,low=lo,high=hi,scale=SIG2):
            val,x,m=win
            print(json.dumps(dict(i=i,p=x.tolist(),cmd=cmd,cost=val,score=m,sigma=d)),file=f,flush=True)
            if i%10==0 or i==steps-1:
                z=elite[2]
                print(i,round(elite[0],4),np.round(z['trend'],4),np.round(z['rms_path'],4),round(z['heat_proxy'],2),round(time.perf_counter()-base,1),flush=True)
if __name__=='__main__':search(sys.argv[1],sys.argv[2],int(sys.argv[3]),float(sys.argv[4]),int(sys.argv[5]),sys.argv[6]if len(sys.argv)>6 else 'first-weights')
