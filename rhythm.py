"""Evaluate full-period sensor feedback in the low-speed simulation."""
from servo import *
from rig import Terrain,Lab
from paired_motion import vector
import time,sys
class Rhythm(Servo):
    def command(self,x):
        if self.which!='y':
            return super().command(x)
        kp,ki,step,by,br,gain,steer,threshold=self.gains.get('y',(.17,.17,.13,1.,1.,.85,1.,.002))
        if self.count==1:
            self.samples.clear();self.running[:]=0.;self.integral[:]=0.;self.trim[:]=0.
            self.target=np.zeros(3)
            self.period=1./(.02*self.p['y'][2]);self.next=round(self.period)+35.
        cmd=x[6:9].astype(float)
        q=np.asarray(estimate(x,3));q+=np.array([0.,.0028*by,.0021*br])
        self.samples.append(q);self.running+=q
        n=math.floor(self.period)
        if len(self.samples)>n+1:self.running-=self.samples.popleft()
        if self.count>=self.next:
            self.next+=self.period
            avg=(self.running-(n+1-self.period)*self.samples[0])/self.period
            err=cmd-avg
            err=np.sign(err)*np.maximum(0.,np.abs(err)-threshold)
            z=correction(self.which,err)
            z*=np.array([1.,gain,steer])
            cap=np.array([.014,.008,.045])
            self.integral=np.clip(self.integral*.945+ki*self.period*.02*z,-cap,cap)
            self.target=np.clip(self.integral+kp*z,-cap,cap)
        self.trim+=step*(self.target-self.trim)
        cc=cmd.copy();cc[1]=shaping('y',cmd[1])
        out=x.copy()
        out[6:9]=cc+self.trim;out[7]=float(np.clip(out[7],.008,.104))
        return out
def search(path,axis,do):
    p=read_coefficients('trialD.json')
    terrain=[Terrain(), Terrain(friction=.75),Terrain(friction=1.24),Terrain(load=1.5),Terrain(inertia_offset=.025)]
    grids=[Lab(tr)for tr in terrain]
    cmd=vector(axis);st=time.monotonic()
    rng=np.random.default_rng(319449)
    initial=[(.17,.17,.13,1.,1.,.85,1.,.002),(.045,.18,.10,.8,.9,1.,.85,.001),(.0,.32,.10,1.,1.,1.,.88,.0007),(0,0,.1,0.,0.,1.,1.,.0)]
    with Path(path+'.jsonl').open('x')as f:
        for i in range(do):
            v=initial[i]if i<len(initial)else rng.uniform([.0,.032,.02,.15,.05,.4,.6,.0001],[.26,.42,.3,1.62,1.65,1.36,2.,.0052])
            tests=[];pen=[]
            for j,lab in enumerate(grids):
                a=Rhythm(lab.net,p,{axis:v})
                s,t=lab.test(cmd,seconds=8.0,control=a,stop=1.5,trace=True)
                if s['fallen']:
                    pen.append(100.);tests.append([0.,0.,0.,0.,0.]);continue
                pose=t['signals'][:400,[0,1,3]]
                rms=float(np.mean(pose[:,2]**2)**.5)
                loss=abs(s['vx'])*25+abs(s['vy']-.05)*35+abs(s['yaw'])*18+rms*2.6+max(0,s['heat_proxy']-171.)*.005+max(0,s['stop_speed']-.005)
                tests.append([s['vx'],s['vy'],s['yaw'],rms,s['heat_proxy']]);pen.append(loss)
            score=float(np.mean(pen)+.25*max(pen)+.35*pen[0])
            print(json.dumps(dict(i=i,cost=score,runs=tests,p=list(v))),file=f,flush=True)
            print(i,round(score,4),np.round(np.asarray(tests)[:,1:3].ravel(),3),round(time.monotonic()-st,1),flush=True)
if __name__=='__main__':search(sys.argv[1],sys.argv[2],int(sys.argv[3]))
