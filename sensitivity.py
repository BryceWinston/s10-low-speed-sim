from paired_motion import *
from odometry import estimate
from motion_fit import window
import sys
def sensor_eval(lab,p,axis,seconds=4.8,delta=None,mode=3):
    nominal=vector(axis)
    net=Controller(lab.net,p);t=0
    def control(x):
        nonlocal t
        t+=1
        y=x.copy()
        if delta is not None:
            y[6:9]+=delta[:3]
        r=net(y)
        if delta is not None:
            r[12:]+=np.array([1,-1,1,-1])*delta[3]*.181/.405*min(1,t/29)
        return r
    m,d=lab.test(nominal,seconds=seconds,control=control,trace=True)
    if m['fallen']:return np.full(3,50.)
    return np.array(window(d['signals'],p[axis][2])[0])
def jac(params,axis,spec):
    n=Lab(spec)
    c=sensor_eval(n,params,axis)
    a=[]
    for k,r in enumerate([.006,.005,.01,.065]):
        tmp=np.zeros(4);tmp[k]=r
        a.append((sensor_eval(n,params,axis,delta=tmp)-sensor_eval(n,params,axis,delta=-tmp))/(2*r))
    return c,np.array(a).T
if __name__=='__main__':
    p=read_coefficients('trialD.json')
    for name,tr in [('flat',Terrain()),('grip',Terrain(friction=1.2)),('smooth',Terrain(friction=.75)),('load',Terrain(load=1.5)),('sym',Terrain(inertia_offset=0.))]:
        for axis in sys.argv[1:]:
            y,x=jac(p,axis,tr)
            print(name,axis,np.round(y,4),np.round(x,3).tolist(),flush=True)
