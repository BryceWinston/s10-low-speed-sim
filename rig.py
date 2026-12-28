"""S10 offline physics laboratory. No DDS, ROS nodes, device or network IO.
Run from this directory. S10_SDK points to an unmodified sdk_deploy checkout.
"""
from __future__ import annotations
import os,math,re,time,copy,hashlib
from pathlib import Path
from dataclasses import dataclass
import numpy as np
import mujoco as mj
import onnxruntime as ort

SDK=Path(os.environ.get("S10_SDK","../S10/upstream"))/"src/S10_sdk_deploy"
ASSETS=SDK/"S10_description/s10_mjcf"
POLICY=SDK/"policy/policy.onnx"
XML=ASSETS/"mjcf/S10.xml"
DT=.001
TICKS=20
RF=np.array([0,1,2,4,5,6,8,9,10,12,13,14,3,7,11,15])
PR=np.argsort(RF)
D0=np.array([.05,-.35,.65,0,-.05,-.35,.65,0,.05,.35,-.65,0,-.05,.35,-.65,0],np.float32)
INIT=np.array([-.438,-1.16,2.76,0,.438,-1.16,2.76,0,-.438,1.16,-2.76,0,.438,1.16,-2.76,0],np.float32)
SCALE=np.tile(np.array([.125,.25,.25,5.],np.float32),4)
STANCE=np.tile([120.,120.,120.,0.],4)
DAMP_UP=np.tile([2.,2.,2.,1.],4)
RKP=np.tile([80.,80.,80.,0.],4)
RKD=np.tile([2.,2.,2.,.8],4)
ORDER=[f'{p}_{j}_joint'for p in ('fl','fr','hl','hr')for j in ('hipx','hipy','knee','wheel')]
ZERO=(0.,0.,0.)

def digest(z: Path):
    return hashlib.sha256(z.read_bytes()).hexdigest()

def session(path=POLICY):
    so=ort.SessionOptions();so.intra_op_num_threads=1;so.inter_op_num_threads=1
    so.execution_mode=ort.ExecutionMode.ORT_SEQUENTIAL;so.graph_optimization_level=ort.GraphOptimizationLevel.ORT_ENABLE_EXTENDED
    so.add_session_config_entry('session.intra_op.allow_spinning','0')
    src=path if isinstance(path,bytes) else Path(path).read_bytes()
    engine=ort.InferenceSession(src,sess_options=so,providers=['CPUExecutionProvider'])
    assert engine.get_inputs()[0].name=='obs' and engine.get_outputs()[0].name=='actions'
    return engine

def load_body(obstacle=None,preview=None):
    # When fitting many runs it is safe to omit only the non-colliding
    # decoration meshes. The full MJCF remains the validation default.
    if preview is None:preview=os.getenv("HEADLESS_FIT")=="1"
    if obstacle is None and not preview:
        try:return mj.MjModel.from_xml_path(str(XML))
        except ValueError:pass
    xml=XML.read_text(encoding='utf8').replace('meshdir="../meshes/"','')
    if preview:
        xml,n1=re.subn(r'<mesh [^>]*?/>','',xml)
        xml,n2=re.subn(r'<geom type="mesh" class="visual" mesh="[^"]+"/>','',xml)
        assert n1==n2==17 and xml.count('<inertial ')==17
        assert 'contype="0" conaffinity="0"'in xml
    assets={f:(ASSETS/'meshes'/f).read_bytes() for f in re.findall(r'<mesh [^>]*?file="([^"]+)"',xml)}
    if obstacle is not None:
        x,width,height=map(float,obstacle)
        assert .1<=x<6. and 0<width<1.1 and .0<height<.26
        geom=f'<geom name="lab_ledge" type="box" pos="{x:.8f} 0 {height/2:.8f}" size="{width/2:.8f} 4 {height/2:.8f}" friction="1 0.01 0.001" condim="3"/>'
        xml=xml.replace('</worldbody>',geom+'</worldbody>')
    return mj.MjModel.from_xml_string(xml,assets=assets)

def standing(height):
    h=math.acos(min(1.,height/.36))
    return np.asarray([0,-h,2*h,0, 0,-h,2*h,0, 0,h,-2*h,0, 0,h,-2*h,0],float)
def spline(z):
    s=max(0.,min(1.,z));return s*s*(3.-2.*s)
def ramp(when,init=INIT):
    if when<=2.:
        z=when*.5;fraction=spline(z);diff=standing(.08)-init
        return init+diff*fraction,diff*(3.*z*(1.-z))
    def at(t):return standing(.08+.2*spline((t-2.)/2.))
    pos=at(when)
    return pos,(at(when+.005)-pos)*200

def gravity(q):
    w,x,y,z=q
    return (2*(w*y-x*z),-2*(w*x+y*z),2*(x*x+y*y)-1.)
def yaw(q):
    w,x,y,z=q
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
def observation(d,cmd,memory):
    x=np.empty(57,dtype=np.float32)
    x[:3]=d.sensordata[7:10]*.25
    x[3:6]=gravity(d.sensordata[:4])
    x[6:9]=cmd
    x[9:25]=(d.qpos[7:][RF].astype(np.float32)-D0[RF]);x[21:25]=0.
    x[25:41]=d.qvel[6:][RF]*.05
    x[41:57]=memory
    return x
def goals(raw,i):
    ratio=min(i/150.,1.)
    out=raw[PR]*np.float32(ratio)*SCALE+D0
    vel=np.zeros(16);vel[3::4]=out[3::4];out[3::4]=0.
    if i>=150:return RKP,RKD,out,vel
    return RKP*(.2+.8*ratio),RKD*1.5,out,vel
def actuate(d,targets):
    kp,kd,pos,vel=targets
    d.ctrl[:]=kp*(pos-d.qpos[7:])+kd*(vel-d.qvel[6:])
def infer(net,x):
    return net.run(['actions'],{'obs':x[None]})[0].reshape(16)

@dataclass(frozen=True)
class Terrain:
    friction:float=1.
    inertia_offset:float|None=None
    load:float=0.
    obstacle:tuple|None=None
    damping:float=1.

class Lab:
    def __init__(self,terrain=Terrain(),preidle=.0,settle=4.,network=None):
        self.net=session() if network is None else network
        self.terrain=terrain;self.settle=settle
        self.m=m=load_body(terrain.obstacle)
        m.opt.timestep=DT
        assert (m.nq,m.nv,m.nu)==(23,22,16)
        assert [m.actuator(i).name for i in range(16)]==ORDER
        m.geom_friction[:,0]*=terrain.friction
        m.dof_damping[6:]*=terrain.damping
        idx=m.body("base_link").id
        if terrain.inertia_offset is not None:m.body_ipos[idx,1]=terrain.inertia_offset
        if terrain.load:
            scale=(m.body_mass[idx]+terrain.load)/m.body_mass[idx]
            m.body_inertia[idx]*=scale;m.body_mass[idx]+=terrain.load
        d=mj.MjData(m)
        if terrain.load or terrain.inertia_offset is not None:mj.mj_setConst(m,d)
        d.qpos[:7]=[0.,-2.5,.2,1.,0.,0.,0.];d.qpos[7:]=INIT
        mj.mj_forward(m,d)
        for i in range(round(1000*preidle)):mj.mj_step(m,d)
        initial=d.qpos[7:].copy()
        for i in range(4000):
            if i%5==0:
                p,v=ramp(i*DT,initial)
                target=(STANCE,DAMP_UP,p,v)
            actuate(d,target);mj.mj_step(m,d)
        self.stand=copy.copy(d)
        self.stand_xyz=d.qpos[:3].copy()
        self.ready=self.settle_pose(self.net,settle)
    def settle_pose(self,net,settle):
        d=copy.copy(self.stand);a=np.zeros(16,np.float32);count=round(settle/.02)
        for k in range(count):
            x=observation(d,ZERO,a);a=infer(net,x);target=goals(a,k)
            for _ in range(TICKS):actuate(d,target);mj.mj_step(self.m,d)
        return (d,a,count)
    def test(self,cmd,seconds=6.,control=None,*,ref=None,full=False,stop=0.,lag=0,seed=0,noise=0.,trace=False):
        # Optional control is a pure function of the public policy input.
        net=self.net if ref is None else ref
        d0,a,count=self.settle_pose(net,self.settle)if full else self.ready
        d=copy.copy(d0);a=a.copy();target=goals(a,count-1)
        start=d.qpos[:3].copy();startyaw=yaw(d.qpos[3:7]);m=self.m
        turns=round(seconds/.02);height=round(stop/.02)
        feats=[];poses=[];torque=[];speeds=[];states=[];actions=[]
        err=0;rng=np.random.default_rng(seed)
        for k in range(turns+height):
            if callable(cmd):c=cmd(k*.02)
            else:c=cmd
            x=observation(d,ZERO if k>=turns else c,a)
            if noise:
                x[:6]+=rng.normal(size=6)*noise;x[9:21]+=rng.normal(size=12)*noise
                x[25:41]+=rng.normal(size=16)*noise
            if trace:states.append(x.copy())
            a=infer(net,x) if control is None else np.asarray(control(x),np.float32).reshape(16)
            if trace:actions.append(a.copy())
            if not np.isfinite(a).all():raise ValueError("non finite action")
            nxt=goals(a,count+k)
            for b in range(TICKS):
                if b==lag:target=nxt
                actuate(d,target)
                mj.mj_step(m,d)
                torque.append(d.qfrc_actuator[6:].copy())
                if b%5==4:speeds.append(d.qvel[6:].copy())
            poses.append(d.qpos.copy())
            feats.append([*d.qpos[:3],yaw(d.qpos[3:7]),*gravity(d.qpos[3:7])[:2],*d.qvel[:6]])
            if d.qpos[2]<.135 or gravity(d.qpos[3:7])[2]>-.55:err+=1
            if err>4:break
        q=np.asarray(feats)
        if not np.isfinite(q).all():raise ValueError("non finite state")
        q[:,3]=np.unwrap(np.r_[startyaw,q[:,3]])[1:]
        q[:,:3]-=start
        q[:,3]-=startyaw
        xy=q[:,:2].copy()
        cy=math.cos(startyaw);sy=math.sin(startyaw)
        q[:,0]=xy[:,0]*cy+xy[:,1]*sy
        q[:,1]=-xy[:,0]*sy+xy[:,1]*cy
        tor=np.asarray(torque);dq=np.asarray(speeds)
        result=summary(q[:turns],tor[:turns*TICKS],dq[:turns*4],start)
        result.update(fallen=bool(err),elapsed=len(q)*.02,initial_yaw=startyaw)
        if height and len(q)>turns:
            r=q[turns:];result['stop_delta']=(r[-1,:4]-q[turns-1,:4]).tolist()
            result['stop_speed']=float(np.mean(np.linalg.norm(r[-25:,6:8],axis=1)))
            result['stop_spin']=float(np.mean(abs(r[-25:,11])))
        if trace:return result,dict(start=start,poses=np.array(poses),signals=q,torque=tor,velocity=dq,obs=np.asarray(states),raw=np.asarray(actions))
        return result
def summary(q,t,dq,start):
    n=len(q)
    avg=q[-1,:4]/(.02*n);skip=min(n//3,80)
    stable=(q[-1,:4]-q[skip-1,:4]if skip else q[-1,:4])/(.02*(n-skip))
    bodyv=q[:,6:9];omega=q[:,9:12]
    g=np.linalg.norm(q[:,4:6],axis=1)
    sq=(t*t).mean(axis=0)
    work=np.abs((t[4::5]*dq)).mean(axis=0)
    rms=lambda x:float(np.sqrt(np.mean(x*x)))
    return dict(vx=float(avg[0]),vy=float(avg[1]),yaw=float(avg[3]),steady=[float(stable[i])for i in (0,1,3)],
        dx=float(q[-1,0]),dy=float(q[-1,1]),turn=float(q[-1,3]),
        heat_proxy=float(sq.sum()),hot_joint=float(sq.max()),power_proxy=float(work.sum()),
        peak_tau=float(np.max(np.abs(t))),joint_rms=rms(dq),
        joint_accel=rms(np.diff(dq,axis=0)*200),roll_pitch_rate=rms(omega[:,:2]),vertical=rms(bodyv[:,2]),
        peak_tilt=float(np.arcsin(min(1.,g.max()))),tilt_rms=rms(g),min_z=float(start[2]+q[:,2].min()),height=float(start[2]+q[:,2].mean()),
        max_side=float(np.abs(q[:,1]).max()))
if __name__=='__main__':
    import json
    start=time.monotonic();print("model",digest(XML),digest(POLICY))
    r=Lab();print('stand',r.stand_xyz,'settled',r.ready[0].qpos[:7],flush=True)
    print('x y yaw | vx vy yaw | tau2 tiltRMS jointRMS vertical angular height fall seconds')
    with Path('baseline.jsonl').open('x')as f:
        for c in [ZERO]+[tuple(t if axis==i else 0. for i in range(3))for axis in range(3)for t in (.05,-.05,.15,.35)]:
            m=r.test(c,seconds=7.,stop=2.)
            print(*c,'|',' '.join(f'{m[k]:.5f}'for k in ('vx','vy','yaw','heat_proxy','tilt_rms','joint_rms','vertical','roll_pitch_rate','height')),m['fallen'],round(time.monotonic()-start,2),flush=True)
            print(json.dumps(dict(cmd=c,**m)),file=f,flush=True)
