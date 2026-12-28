"""Separation of short fitting windows from new long and perturbed cases."""
from motion_fit import *
def emit(tags,out):
    duty={}
    for axis,tag in zip(('y','yn','r','rn'),tags):
        r=load([tag])[0];assert r['cmd']==list(CASES[axis])
        duty[axis]=[float(x)for x in r['p']]
        print(axis,tag,r['i'],round(r['cost'],6))
    Path(out+".json").open("x").write(json.dumps(duty,indent=2))
def read(name):
    return {k:np.array(a)for k,a in json.loads(Path(name+".json").read_text()).items()}
def fmt(z,command):
    if z.get('fallen'):return "lost posture"
    return ' '.join(f"{v:.5f}"for v in [z['vx'],z['vy'],z['yaw'],*z['trend'],z['swing'][3],z['peak_tilt'],z['heat_proxy'],z['hot_joint'],z['roll_pitch_rate'],z['vertical'],min(z['air']),min(z['lift']),max(z['steps'])])
def long(name,tag,tests):
    p=read(name)
    with Path(tag+'.jsonl').open('x')as out:
        current=None
        for label,secs,terrain,opts in tests:
            if current!=terrain:lab=Lab(terrain);current=terrain
            for axis in p:
                cmd=CASES[axis]
                z=run(lab,p[axis],cmd,secs,kw=opts)
                print(label,axis,fmt(z,cmd),flush=True)
                print(json.dumps(dict(axis=axis,cmd=cmd,label=label,params=name,time=secs,terrain=terrain.__dict__,settings=opts,score=z)),file=out,flush=True)
def setA():
 return [('8s',8,Terrain(),{}),('15s',15,Terrain(),{}),('30s',30,Terrain(),{}),
         ('dry',7,Terrain(friction=1.12),{}),('smooth',7,Terrain(friction=.78),{}),
         ('center',7,Terrain(inertia_offset=0.),{}),('load',7,Terrain(load=1.2),{}),
         ('lag',7,Terrain(),dict(lag=5)),('noise',7,Terrain(),dict(noise=.0018,seed=28))]
if __name__=='__main__':
 if sys.argv[1]=='emit':emit(sys.argv[3:],sys.argv[2])
 elif sys.argv[1]=='probe':long(sys.argv[2],sys.argv[3],setA())
