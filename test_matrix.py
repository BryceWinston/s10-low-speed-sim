"""One-off validation scenarios for the simulator; never uses a network."""
from paired_motion import *
def combine(a,b,target):
    x=json.loads(Path(a+'.json').read_text())
    y=json.loads(Path(b+'.json').read_text())
    x['r']=y['r']
    Path(target+'.json').open('x').write(json.dumps(x,indent=2))
def domain():
    for key,terrain in [('flat',Terrain()),('grip',Terrain(friction=1.22)),('plain',Terrain(friction=.85)),
        ('slick',Terrain(friction=.67)),('load1',Terrain(load=1.0)),('load2',Terrain(load=2.3)),
        ('trim',Terrain(inertia_offset=.043)),('half',Terrain(inertia_offset=.02865)),('sym',Terrain(inertia_offset=.0))]:
        yield key,terrain,4.,10.,{},.05
    for dt in (2,5,10,14):yield 'delay'+str(dt),Terrain(),4.,10.,{'lag':dt},.05
    for amp in (.0005,.002,.005):yield 'perturb'+str(amp),Terrain(),4.,10.,{'noise':amp,'seed':997},.05
    for pre in (3.12,3.5,4.5,5.0,6.,8.,11.7):yield 'wait'+str(pre),Terrain(),pre,10.,{},.05
    for length in (1.5,3.,6.,18.,30.,60.):yield 'duration'+str(length),Terrain(),4.,length,{},.05
def scalegrid():
    for x in (.01,.015,.02,.025,.03,.035,.04,.045,.0475,.05,.0525,.055,.06,.065,.07,.075,.08,.09,.1,.11,.12,.13,.15):
        yield 'mag'+str(x),Terrain(),4.,8.,{},x
def get(lab,p,c,sec=8.,opts=None,stop=2.):
    fn=Controller(lab.net,p)
    m,t=lab.test(c,sec,control=fn,stop=stop,trace=True,**(opts or {}))
    m['changes']=fn.changes
    if not m['fallen']:
        n=round(sec*50)
        m['yaw_rate_rms']=float(np.mean((t['signals'][:n,11]-c[2])**2)**.5)
        m['path_rms']=np.sqrt(np.mean((t['signals'][:n,[0,1,3]]-np.array(c)[None,:]*np.arange(1,n+1)[:,None]*.02)**2,axis=0)).tolist()
        m.update(footstats(lab,dict(poses=t['poses'][:n])))
    return m
def group(profiles,name,what,axes,mode):
    p=read_coefficients(profiles+'.json')
    items=domain() if what=='domain' else scalegrid()
    lab=None;current=None;started=time.perf_counter()
    with Path(name+'.jsonl').open('x')as f:
        for key,terrain,settle,secs,options,size in items:
            if current!=(terrain,settle):
                lab=Lab(terrain,settle=settle);current=(terrain,settle)
            report=[]
            for axis in axes.split(','):
                cmd=vector(axis,size)
                if mode!='pair':
                    m=get(lab,p,cmd,secs,options)
                    row={'adapt':m}
                else:
                    row,_,_=run_pair(lab,p,cmd,secs,**options)
                    m=row['adapt']
                report.append('F' if m['fallen'] else '/'.join(str(round(m[a]*1000)) for a in ('vx','vy','yaw')))
                print(json.dumps(dict(key=key,profiles=profiles,terrain=terrain.__dict__,axis=axis,command=cmd,settle=settle,seconds=secs,options=options,**row)),file=f,flush=True)
            print(key,' '.join(report),round(time.perf_counter()-started,2),flush=True)
if __name__=='__main__':
    if sys.argv[1]=="mix":combine(*sys.argv[2:])
    else:group(*sys.argv[1:])
