"""Reduced simulator candidate. Keep the original roll and startup curve.
Update only after the policy has handed back to straight factory travel.
The input is the same 57-number vector the simulator passes to the model.
"""
import numpy as np
from sandbox_motion import spline
from rig import infer
def trial_type(core,values):
    cut,span,front,rear,limit,fade,lag,cooldown,standby,horizon,roll_limit,allowance,impact=values
    class Measured(core):
        def __init__(self,policy,p=None):
            super().__init__(policy,p)
            self.armed=False;self.moving=False;self.smooth=0.;self.frames=0
            self.stalled=0;self.phase=-1;self.counted=0;self.idle=0.;self.bound=0.
        def response(self,original,command,was_rolling):
            v=float(original[6])
            if self.which!='factory' or not .30<v<.83 or abs(original[7])>.001 or abs(original[8])>.001 or original[5]>-.959:
                self.armed=False
                return command
            if was_rolling:
                self.armed=True;self.moving=False
                self.smooth=0.;self.stalled=0;self.phase=-1;self.bound=v;self.idle=0.
            if not self.armed:return command
            if abs(v-self.bound)>.02 or self.count>253:
                self.armed=False
                return command
            fore=-.81*float(original[37]+original[38])
            hind=-.81*float(original[39]+original[40])
            progress=.5*(fore+hind)
            self.smooth+=.26*(progress-self.smooth)
            if self.smooth>.73*v:self.moving=True
            if not self.moving or self.count<18:return command
            if ((.63*progress+.37*fore<cut*v and self.smooth<.93*v)or min(fore,hind)<impact*v):
                self.stalled+=1
            else:self.stalled=max(0,self.stalled-1)
            if self.phase<0 and self.stalled>lag:self.phase=0
            if self.phase<0:return command
            t=self.phase;self.phase+=1
            if t<span:
                k=spline((t+1)/max(3.,.34*span))*spline((span-t)/max(4.,.42*span))
                k*=spline((-float(original[5])-.963)/.028)
                # Predict the short-term gravity direction from the available
                # body rates. Back off the additional correction as the
                # vehicle tilts. Do not add a second pulse to the manoeuvre.
                gx,gy,gz=map(float,original[3:6])
                wx,wy,wz=(4.*float(y)for y in original[:3])
                future=gx+horizon*(wz*gy-wy*gz)
                sideways=gy+horizon*(wx*gz-wz*gx)
                if limit>0.:
                    k*=spline((limit-max(abs(future),abs(gx)))/fade)
                if roll_limit>0.:
                    k*=spline((roll_limit-max(abs(sideways),abs(gy)))/(.5*roll_limit))
                out=command.copy()
                for index,delta in ((0,front),(3,front),(6,-rear),(9,-rear)):
                    # Compare predicted position changes to the original
                    # target. A finite allowance restrains the added simulated
                    # tracking error. It is not a thermal sensor.
                    scale=1.
                    if allowance>0. and k>0.:
                        for j,h in ((index+1,-.5*delta),(index+2,delta)):
                            diff=.25*float(command[j])-float(original[9+j])
                            step=k*h
                            if abs(step)>1.e-12 and diff*step>=0.:
                                scale=min(scale,max(0.,(allowance-abs(diff))/abs(step)))
                    out[index+1]-=2.*delta*k*scale
                    out[index+2]+=4.*delta*k*scale
                self.counted+=1
                return out
            if t>=span+cooldown and self.stalled>=21:self.idle=min(1.,self.idle+.06)
            else:self.idle=max(0.,self.idle-.04)
            if self.idle>0.:
                corr=original.copy();corr[6]=v*(1.-self.idle*standby)
                return infer(self.net,corr)
            return command
        def __call__(self,x):
            prev=self.which
            raw=super().__call__(x)
            return self.response(x,raw,prev=='roll')
    return Measured
