"""Offline-only analysis of low-speed gait primitives in the SDK dynamics.
Not connected to robot hardware or middleware.
"""
from rig import *
from itertools import product
import json,sys
from math import sin,cos,pi
# per-leg frames
front=np.array([1,1,-1,-1.])
side=np.array([1,-1,1,-1.])
pair=side*front
def offsets(h,k,hip_f=0.,hip_r=0.,hip_bias=0.,k_bias=0.,slant=0.):
    a=np.zeros((4,4))
    a[:,0]=side*h+hip_bias
    a[:,2]=front*(k+side*k_bias+front*slant)
    a[:,1]=-.5*a[:,2]+np.array([hip_f,hip_f,hip_r,hip_r])
    return a
def encode(u):
    return ((u.reshape(16)-D0)/SCALE)[RF].astype(np.float32)
def decode(a):
    return (D0+SCALE*a[PR]).reshape(4,4)
def static(h,k,u=(0.,0.,0.),**more):
    out=offsets(h,k,**more)
    out[:,3]=(-u[0]+.18*side*u[2])/.081
    return encode(out)
def generator(p):
    h,k,hz,step,lift,alpha,phase,lean,trim,skip,roll,yawtrim=p
    def cycle(t,cmd):
        x,y,r=cmd
        th=t*hz*2*pi
        swing=pair*cos(th+phase)
        sway=step*pair*sin(th)*(y+front*r*.228)/.05
        opening=h*side+sway+lean
        bend=k-lift*swing+side*(alpha*sway+trim)
        goal=np.zeros((4,4))
        goal[:,0]=opening+roll*pair*cos(th)
        goal[:,1]=front*(-bend*.5)+skip
        goal[:,2]=front*bend
        goal[:,3]=-(x-.18*side*(r+yawtrim))/.081
        return encode(goal)
    return cycle
def transition(steps,source,fn):
    k=0
    def policy(obs):
        nonlocal k
        value=fn(k*.02,obs[6:9]);k+=1
        if k<steps:
            w=spline(k/steps)
            return w*value+(1.-w)*source
        return value
    return policy
def footstats(lab,trace):
    m=lab.m;d=mj.MjData(m)
    ids=np.array([m.body(f'{p}_wheel').id for p in ('fl','fr','hl','hr')])
    geom=[next(i for i in np.where(m.geom_bodyid==idx)[0]if m.geom_type[i]==mj.mjtGeom.mjGEOM_CYLINDER) for idx in ids]
    probes=[];travel=[];air=[]
    for pos in trace['poses']:
        d.qpos[:]=pos;mj.mj_forward(m,d)
        cycles=d.geom_xmat[geom,:].reshape(4,3,3)
        z=abs(cycles[:,2,2])
        edge=d.geom_xpos[geom,2]-.081*np.sqrt(np.maximum(0,1-z*z))-.0185*z
        probes.append(edge);travel.append(d.geom_xpos[geom,:])
    a=np.asarray(probes);b=np.asarray(travel);s=min(100,len(a)//3)
    clearance=np.max(a[s:],axis=0)
    lifted=a[s:]>.0015
    changes=(lifted[1:]&~lifted[:-1]).sum(axis=0)
    move_y=np.abs(np.diff(b[s:,:,1],axis=0))
    return dict(lift=clearance.tolist(),air=lifted.mean(axis=0).tolist(),steps=changes.tolist(),contact_move=float(np.mean(move_y*(~lifted[1:]))/.02))
def formatted(m):
    return ' '.join(f"{m[k]:.5f}"for k in ('vx','vy','yaw','heat_proxy','hot_joint','tilt_rms','roll_pitch_rate','vertical','joint_accel','height'))
def brief(lab,c,ctrl,sec=4.,show=True):
    z,t=lab.test(c,seconds=sec,control=ctrl,trace=True)
    legs=footstats(lab,t)
    if show:print(formatted(z),np.round(legs['lift'],4),np.round(legs['air'],3),flush=True)
    return z,t,legs
def first(lab):
    print('vx vy yaw tau2 hot tilt omega vertical accel z | 4x clearance | 4x air duty')
    c=(.05,0.,0.)
    for h,k in product([-.03,.035,.095,.17,.25],[.24,.46,.65]):
        a=static(h,k,c)
        g=transition(32,lab.ready[1],lambda t,v:a)
        z,t=lab.test(c,seconds=4.,control=g,trace=True)
        print(h,k,formatted(z),np.round(t['poses'][-1,7::4],3),flush=True)
    p=[.095,.53,1.18,.038,.21,2.,0,0.,.012,0.,0.,0.]
    for lift in (.10,.15,.20,.25,.30,.36):
        p[4]=lift
        fn=generator(p)
        c=(0.,.05,0.)
        print('lift',lift, end=' ');brief(lab,c,transition(28,lab.ready[1],fn))
if __name__=='__main__':first(Lab())
