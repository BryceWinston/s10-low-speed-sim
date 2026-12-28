"""Simulation-only adapter. This module has no interface to a physical robot.
Inputs are SI commands embedded in a policy observation, not joystick scales.
"""
from pathlib import Path
import numpy as np
import math,json
from rig import infer
from sandbox_motion import static, transition, spline
from periodic import policy, extend
from scan import mirrored
def read_coefficients(path):
    m=json.loads(Path(path).read_text())
    assert set(m)=={'y','yn','r','rn'}
    base={k:np.asarray(v,dtype=np.float64)for k,v in m.items()}
    if len(base['r'])==28:base['rn']=mirrored(base['r'])
    assert all(np.all(np.isfinite(v))and len(v)in (28,54) for v in base.values())
    return {k:extend(v)for k,v in base.items()}
def choose(cmd):
    x,y,a=cmd
    if abs(x)>.17 or abs(y)>.113 or abs(a)>.16:return 'factory'
    if max(abs(x),abs(y),abs(a))<.004:return 'stop'
    if abs(y)>.006 and abs(y)>.29*abs(a):return 'y' if y>0 else 'yn'
    if abs(a)>.011:return 'r'if a>0 else 'rn'
    return 'roll'
class Controller:
    def __init__(self,net,p):
        self.net=net
        self.p=p
        self.which='factory';self.count=0;self.changes=[]
        self.age=0;self.prim=None;self.anchor=None;self.soft=0
    def command(self,obs):
        return obs
    def roll(self,x,stopped):
        cmd=x[6:9]
        wheel=0. if stopped else cmd[0]
        turn=0. if stopped else .008
        return static(.017,.65,(wheel,0.,turn),hip_bias=.0118)
    def __call__(self,obs):
        if obs.shape!=(57,) or not np.all(np.isfinite(obs)):
            raise ValueError("simulation observation must be finite, 57-dimensional")
        mode=choose(obs[6:9])
        if mode=='stop':mode='factory' if self.which=='factory' else 'hold'
        if obs[5]>-.96:mode='factory'
        if mode!=self.which:
            prev=self.which
            self.which=mode;self.count=0;self.anchor=obs[41:57].copy();self.changes.append((self.age,mode))
            self.prim=policy(self.p[mode],self.anchor,1)if mode in self.p else None
            self.soft=29 if prev=='factory' else 20
            if mode=='hold':self.soft=22
            if mode=='factory':self.soft=9
        self.age+=1;self.count+=1
        if self.which=='factory':
            raw=infer(self.net,obs)
        elif self.which in ('roll','hold'):raw=self.roll(obs,self.which=='hold')
        else:raw=self.prim(self.command(obs))
        if self.count<self.soft:
            w=spline(self.count/self.soft)
            raw=(1-w)*self.anchor+w*raw
        if not np.all(np.isfinite(raw)):raise ValueError("invalid simulation output")
        return raw.astype(np.float32,copy=False)
