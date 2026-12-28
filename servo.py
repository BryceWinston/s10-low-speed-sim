"""Per-cycle, low-gain motion correction for the S10 *simulation*.
Uses only the policy observation. No ground-truth base position or velocity.
"""
from collections import deque
from motion_adapter import *
from odometry import estimate

def shaping(axis,u):
    # Monotone response curves, including the lateral breakaway region.
    if axis=='y':
        return float(np.interp(u,[0,.012,.025,.04,.055,.07,.095,.13],[0,.035,.0405,.046,.052,.061,.081,.104]))
    if axis=='yn':
        return -float(np.interp(-u,[0,.020,.035,.044,.055,.065,.085,.12],[0,.005,.015,.034,.059,.084,.104,.113]))
    return u
def correction(axis,e):
    x,y,a=e
    if axis=='y':
        du=y*.45
        dr=(a+1.6*du)*.8
        dx=x+.34*du+.21*dr
    elif axis=='yn':
        du=1.43*y;dr=1.65*(a-.12*du);dx=x-.16*dr
    else:
        du=y;dr=1.18*a;dx=x-.116*dr
    return np.array([dx,du,dr])
class Servo(Controller):
    def __init__(self,net,p,settings=None):
        super().__init__(net,p)
        self.gains=settings or {}
        self.samples=deque()
        self.running=np.zeros(3)
        self.integral=np.zeros(3);self.trim=np.zeros(3)
        self.odom=[]
    def command(self,x):
        axis=self.which;cmd=x[6:9].astype(float)
        gains=self.gains.get(axis,self.gains.get('*',(.29,.57,.20,1.,1.)))
        kp,ki,smooth,by,br=gains
        if self.count==1:
            self.samples.clear();self.running[:]=0.;self.integral[:]=0.;self.trim[:]=0.
        q=np.asarray(estimate(x,3))
        if axis=='y':
            q[1]+=.0028*by;q[2]+=.0021*br
        elif axis=='yn':
            q[1]-=.0008*by;q[2]+=.0013*br
        elif axis=='r':
            q[1]+=.00075*by;q[2]+=.0006*br
        else:
            q[1]+=.00075*by;q[2]-=.0006*br
        self.samples.append(q)
        self.running+=q
        period=1./(.02*self.p[axis][2]);n=math.floor(period)
        if len(self.samples)>n+1:self.running-=self.samples.popleft()
        if self.count>=n+23:
            avg=(self.running-(n+1-period)*self.samples[0])/period
            e=correction(axis,cmd-avg)
            limit=np.array([.021,.012 if axis=='y'else .019,.065])
            self.integral=np.clip(.999*self.integral+.02*ki*e,-limit,limit)
            desired=np.clip(self.integral+kp*e,-limit,limit)
            self.trim+=smooth*(desired-self.trim)
        cc=cmd.copy()
        if axis in ('y','yn'):
            cc[1]=shaping(axis,cmd[1])
        else:
            cc[2]*=(1.04 if axis=='r' else 1.)
        r=cc+self.trim
        if axis=='y':r[1]=float(np.clip(r[1],.008,.104))
        if axis=='yn':r[1]=float(np.clip(r[1],-.116,-.004))
        self.odom.append(np.r_[q,r])
        out=x.copy();out[6:9]=r
        return out
if __name__=='__main__':
    from paired_motion import Lab,Terrain,vector
    import test_matrix as test
    import sys
    test.Controller=Servo
    test.group(*sys.argv[1:])
