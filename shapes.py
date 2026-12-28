"""Search only on simulator observations and offline trajectories.
Refuses non-finite commands. This file has no robot interface.
"""
import math,time,json,sys,random
from sandbox_motion import Lab,Terrain,np,encode,static,transition,spline,side,front,pair,footstats
from math import sin,cos,pi
from pathlib import Path
# h,k,f,step,lift,alpha,phase,lean,trim,pitchOffset,square,yawCorr,
# liftAsym,downbeat,foreBias,speedTrim,lateralCounter,loadShift
LO=np.array([-.052,.40,.74,.027,.165,-.6,-.78,-.10,-.16,-.04,-.03,-.55,-.36,-.10,-.045,-.032,-.10,-.08])
HI=np.array([ .105,.93,2.0,.103,.39 ,4., .83, .11, .16, .04, .03, .55, .36, .10, .045, .032, .10, .08])
START=np.array([.021,.62,1.35,.056,.265,1.7,.21,.008,.018,0.,0.,0.,.08,-.025,0.,0.,0.,0.])
SYMS=('h','k','hz','step','lift','alpha','phase','lean','trim','toe','square','turn','asym','down','fore','bias','sway','shift')
CASES={'y':(0.,.05,0.),'yn':(0.,-.05,0.),'r':(0.,0.,.05),'rn':(0.,0.,-.05)}
def waveform(p):
    h,k,hz,step,lift,alpha,phase,lean,trim,toe,square,turn,asym,down,fore,bias,sway,shift=p
    def make(th,cmd):
        x,y,r=cmd
        move=(y+front*r*.228)/.05
        mod=sin(th);c=cos(th+phase)
        swayterm=sway*sin(th+phase)
        liftterm=pair*c
        beat=step*pair*mod*move
        opening=h*side+beat+lean+square*pair*cos(th)+swayterm
        bend=k+side*trim-lift*liftterm*(1.+side*asym)+alpha*side*beat+down*(2*c*c-1)+shift*side*c
        g=np.empty((4,4))
        g[:,0]=opening
        g[:,1]=front*(-bend*.5+fore)+toe
        g[:,2]=front*bend
        g[:,3]=-(x+bias-.181*side*(r+turn))/.081
        return encode(g)
    return make
def wave(p):
    f=waveform(p)
    return lambda t,c:f(t*p[2]*2*pi,c)
def evaluate(lab,p,cmd,seconds=3.2,slow=28,settings=None):
    fn=transition(slow,lab.ready[1],wave(p))
    ans,t=lab.test(cmd,seconds=seconds,control=fn,trace=True,**(settings or {}))
    if not ans['fallen']:ans.update(footstats(lab,t))
    if ans['fallen']:ans.update(dict(lift=[0.]*4,air=[0.]*4,steps=[0]*4,contact_move=1.))
    x=t['signals'];start=min(len(x)//3,45)
    q=x[start:,0:4]
    if len(q)>2:
        n=len(q)
        line=q[:1]+np.linspace(0,1,n)[:,None]*(q[-1:]-q[:1])
        ans['swing']=np.std(q-line,axis=0).tolist()
    else:ans['swing']=[0.]*4
    return ans
def loss(m,cmd,relax=0.0):
    if m['fallen']:return 100.
    cx,cy,cr=cmd
    dx,dy,dz=m['steady']
    sx,sy,sz,sw=m['swing'];w=1.-relax
    a=min(m['air']);lift=min(m['lift'])
    return (
          abs(dx-cx)*14+abs(dy-cy)*24+abs(dz-cr)*9
        + abs(m['vx']-cx)*7+abs(m['vy']-cy)*16+abs(m['yaw']-cr)*6
        + max(0,.08-a)*3.0+max(0,.003-lift)*40
        + m['contact_move']*4.5
        + max(0,m['heat_proxy']-190.)*.003+w*m['heat_proxy']*.0008
        + max(0,m['hot_joint']-76.)*.002
        + w*(m['roll_pitch_rate']*.30+m['vertical']*1.5+m['tilt_rms']*1.7+m['joint_accel']*.0006)
        + 2*sx+3*sy+3*sz+sw)
def first(lab,tag,count,seed,axis='y'):
    path=Path(tag+'.jsonl')
    rng=np.random.default_rng(seed);t=time.perf_counter();champion=1.e5;cmd=CASES[axis]
    with path.open('x')as f:
        for i in range(count):
            p=START.copy()
            if i:
                spread=np.array([.62,.65,.63,.52,.55,.72,.66,.53,.60,.16,.7,.14,.71,.46,.27,.19,.22,.33])
                rand=rng.uniform(-.5,.5,len(p))*spread
                if i%3==1:rand[7:]=0.
                if i%5==2:rand[9:]=0.
                p=np.clip(p+(HI-LO)*rand,LO,HI)
            met=evaluate(lab,p,cmd)
            val=loss(met,cmd)
            print(json.dumps(dict(i=i,p=p.tolist(),cost=val,cmd=cmd,score=met)),file=f,flush=True)
            if val<champion or i%40==39:
                print(i,round(val,3),np.round(met['steady'],4),round(met['heat_proxy'],2),round(min(met['air']),3),round(time.perf_counter()-t,1),flush=True)
                champion=min(champion,val)
def load(tags):
    items=[]
    for t in tags:
        items+=[json.loads(x) for x in Path(t+'.jsonl').read_text().splitlines() if x.endswith('}')]
    return sorted(items,key=lambda h:h['cost'])
def present(a,n=5):
    print('tested',len(a),'best',n)
    for r in a[:n]:
        m=r['score'];print(r['i'],round(r['cost'],4),np.round(m['steady'],4),round(m['heat_proxy']),np.round(m['air'],2),round(m['contact_move'],4),round(m['roll_pitch_rate'],3))
if __name__=='__main__':
    if sys.argv[1]=='survey':first(Lab(),sys.argv[2],int(sys.argv[3]),int(sys.argv[4]),sys.argv[5]if len(sys.argv)>5 else 'y')
    if sys.argv[1]=='report':present(load(sys.argv[2:]))
