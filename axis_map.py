"""Mirrored gait seeds and symmetry tests of the pure action map."""
import json,sys
from pathlib import Path
from periodic import *
from scan import mirrored
from sandbox_motion import decode
def reflect(p,axis):
    # x negates forward and yaw; y negates lateral and yaw.
    assert axis in ('x','y')
    q=mirrored(p) if axis=='x' else p.copy()
    if axis=='x':
        indices=[30,31,34+0,34+1,34+10,34+11,34+12,34+13,34+14,34+15]
    else:
        indices=[7,8,10,11,12,25,26,30,31,32,33]+[34+j for j in (0,1,4,5,6,7,10,11,12,13,16,17,18,19)]
        q[18]=q[18]-math.pi if q[18]>=0 else q[18]+math.pi
    q[indices]*=-1.
    return q
def mapped(a,axis):
    order=[2,3,0,1] if axis=='x' else [1,0,3,2]
    factors=[1,-1,-1,-1]if axis=='x'else [-1,1,1,1]
    b=decode(a)[order]*factors
    return b
def symmetry(data):
    r=np.random.default_rng(65521)
    for key,p in data.items():
        for mirror in ('x','y'):
            f=policy(p,np.zeros(16),1);g=policy(reflect(p,mirror),np.zeros(16),1)
            peak=0.
            for k in range(100):
                x=r.normal(size=57).astype(np.float32)*.065;x[5]=-1.
                z=x.copy();sgn=np.array([-1,1,1] if mirror=='x'else[1,-1,1])
                z[:3]*=-sgn;z[3:6]*=sgn;z[6:9]*=sgn*[1,1,-1]
                z[37:41]*=sgn[0]
                val=max(abs((mapped(f(x),mirror)-decode(g(z))).ravel()))
                peak=max(peak,float(val))
            print(key,mirror,round(peak,9));assert peak<1.e-5
def mirror_set(tag,output):
    data=read(tag);symmetry(data)
    z={'y':reflect(data['yn'],'y'),'yn':reflect(data['y'],'y'),'r':reflect(data['rn'],'x'),'rn':reflect(data['r'],'x')}
    Path(output+'.json').open('x').write(json.dumps({k:v.tolist()for k,v in z.items()},indent=2))
if __name__=='__main__':mirror_set(sys.argv[1],sys.argv[2])
