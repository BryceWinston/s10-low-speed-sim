"""Low-speed oscillatory motion study under fixed-rate simulation.
All loads and heat measurements are proxies. Does not actuate devices.
"""
from shapes import *
from sandbox_motion import decode
EXTRA=np.array([0.,1.,0.,0.,0.,0.,0.,0.,0.,0.])
LOW=np.r_[LO,[-pi,0.,0.,-.05,-.6,-.07,-.8,-.065,-.065,-.075]]
HIGH=np.r_[HI,[pi,5.5,4.,.095,1.5,.10,1.5,.065,.065,.075]]
SIGMA=np.array([.023,.11,.23,.02,.058,.8,.41,.035,.055,.012,.013,.105,.15,.04,.025,.007,.029,.035,
               .71,.72,.55,.031,.35,.025,.35,.019,.019,.031])
def normalize(p):
    t=np.r_[p,EXTRA]if len(p)==18 else np.array(p)
    return np.asarray(t,dtype=float)
def profile(p,src,steps=29):
    ph,gw,gv,gr,gt,gp,gh,s1,s2,cg=p[18:]
    g=waveform(p[:18]);t=0
    def step(x):
        nonlocal t
        cmd=x[6:9];theta=t*p[2]*.02*2*pi+ph
        a=g(theta,cmd)
        wx,wy,wz=4*x[0],4*x[1],4*x[2]
        yaw_corr=gw*(cmd[2]-wz)
        forward_vel=-.081*x[37:41].mean()*20
        forward_corr=gv*(cmd[0]-forward_vel)
        # Smooth differential steering and small attitude corrections.
        a[12:]+=((-forward_corr+side*.18*yaw_corr)/.081/5.).clip(-2.3,2.3)
        a[0:12:3]+=((gt*x[4]-gr*wx)+cg*side*sin(2*theta))/.125
        a[1:12:3]+=(-gh*x[3]-gp*wy)/.25
        a[2:12:3]+=front*pair*(s1*sin(2*theta)+s2*cos(2*theta))/.25
        t+=1
        if t<steps:
            w=spline(t/steps)
            return a*w+src*(1-w)
        return a
    return step
def window(signals,freq):
    # Estimate trend independently of the terminal phase.
    lo=min(46,len(signals)//4);x=signals[lo:,:4]
    t=np.arange(len(x),dtype=float)*.02
    phase=t*2*pi*freq
    X=np.column_stack([np.ones(len(x)),t,np.sin(phase),np.cos(phase),np.sin(phase*2),np.cos(phase*2),np.sin(phase*3),np.cos(phase*3)])
    fit=np.linalg.lstsq(X,x,rcond=None)[0]
    trend=fit[1]
    rms=np.std(x-t[:,None]*trend,axis=0)
    var=np.std(x-X@fit,axis=0)
    return [trend[i].item() for i in (0,1,3)],rms.tolist(),var.tolist()
def run(lab,p,c,seconds=4.0,ticks=29,kw=None):
    fn=profile(p,lab.ready[1],ticks)
    m,t=lab.test(c,seconds=seconds,control=fn,trace=True,**(kw or {}))
    if m['fallen']:return dict(fallen=True,elapsed=m['elapsed'])
    m.update(footstats(lab,t))
    m['trend'],m['swing'],m['var']=window(t['signals'],p[2])
    return m
def scores(m,cmd,stage=0):
    if m['fallen']:return 1.e3-m['elapsed']
    x,y,r=m['trend'];cx,cy,cr=cmd
    sx,sy,sz,sw=m['swing'];vx,vy,vz,vw=m['var']
    turn=cr!=0
    drift=abs(x-cx)*21+abs(y-cy)*29+abs(r-cr)*12
    settled=abs(m['vx']-cx)*11+abs(m['vy']-cy)*20+abs(m['yaw']-cr)*10
    gait=sw*9+4*sx+2*sy+sz*10+vw*9+m['vertical']*2.5+1.8*m['tilt_rms']+.7*m['roll_pitch_rate']
    heat=max(0.,m['heat_proxy']-175.)*.005+m['heat_proxy']*.0007+max(0.,m['hot_joint']-60.)*.003
    gaps=0.
    for height,air in zip(m['lift'],m['air']):
        gaps+=max(0.,.09-air)*1.25+max(0.,.003-height)*20+max(0.,air-.46)*1.2
    gait+=m['joint_accel']*.0015+max(0.,m['peak_tilt']-.09)*3.+m['contact_move']*3.5
    return drift+settled+heat+gaps*(.75 if not stage else 1.)+gait*(.65 if not stage else .94)
def sweep():
    lab=Lab();base=load(['lateralA'])[0]['p']
    for tag in ('y','r'):
        print(tag,'gw gv | trend | avg | yaw wobble | heat | min air | tilt | cost')
        for gw in [0,.5,1.,1.7,2.5,3.5,5.]:
            for gv in [0.,.45]:
                p=normalize(base);p[19]=gw;p[20]=gv
                m=run(lab,p,CASES[tag])
                if m['fallen']:print('unstable',gw,gv);continue
                print(gw,gv,np.round(m['trend'],4),np.round([m['vx'],m['vy'],m['yaw'],m['swing'][3],m['heat_proxy'],min(m['air']),m['tilt_rms'],scores(m,CASES[tag])],4),flush=True)
if __name__=='__main__':sweep()
