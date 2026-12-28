from long_motion import *
from motion_fit import profile
from sandbox_motion import *
def mirrored(p):
    x=np.array(p).copy()
    for k in [9,11,15,16,17,25,26]:x[k]*=-1
    x[18]=x[18]-pi if x[18]>=0 else x[18]+pi
    return x
def probe(a):
    model=Lab()
    p=read(a)
    p['rn']=mirrored(p['r'])
    for tag in ('r','rn','y','yn'):
        cmd=CASES[tag]
        for value in [-.095,-.045,-.02,0.,.02,.045,.095]:
            z=p[tag].copy();z[11]+=value
            m=run(model,z,cmd,5.6)
            print(tag,value,*[round(x,5)for x in [*m['trend'],m['yaw'],m['swing'][3],m['heat_proxy'],min(m['air'])]],flush=True)
def rolling(r):
    for tag,k in [('base',.65),('other',.58)]:
        for v in [.05,0,-.05]:
            for u in [-.025,.0,.025]:
                for step in [.015,.04]:
                    prof=static(step,k,(v,0.,u))
                    f=transition(34,r.ready[1],lambda t,c:prof)
                    m,t=r.test((v,0.,0.),seconds=5.,control=f,trace=True)
                    print(k,v,u,step,' '.join(f"{x:.6f}"for x in [m['vx'],m['vy'],m['yaw'],*m['steady'],m['heat_proxy'],m['tilt_rms'],m['roll_pitch_rate'],m['vertical']]),flush=True)
def static_summary():
    for terrain in [Terrain(),Terrain(inertia_offset=.02865),Terrain(inertia_offset=.0),Terrain(friction=.78),Terrain(load=1.2),Terrain(load=2.4)]:
        lab=Lab(terrain);d,a,k=lab.ready
        x=observation(d,ZERO,a)
        ka=decode(a)[:,:3];q=d.qpos[7:].reshape(4,4)[:,:3]
        tau=80*(ka-q)-2*d.qvel[6:].reshape(4,4)[:,:3]
        print(terrain,'g',np.round(x[3:6],4),'Qx',np.round(q[:,0],4),'Tau',np.round(tau[:,0],4), 'avg',round(tau[:,0].mean(),4),flush=True)
if __name__=='__main__':
    if sys.argv[1]=='static':static_summary()
    if sys.argv[1]=='probe':probe('first-weights')
    if sys.argv[1]=='rolling':rolling(Lab())
