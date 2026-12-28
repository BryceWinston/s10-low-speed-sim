from fit import *
from statistics import mean
from controller_f import DEFAULTS
def suite(seed):
    yield '60s',Terrain(),4.,60.,{}
    yield '90s',Terrain(),4.,90.,{}
    rng=np.random.default_rng(seed)
    for i in range(108):
        t=Terrain(friction=round(float(rng.uniform(.57,1.27)),4),
            damping=round(float(rng.uniform(.84,1.17)),4),
            inertia_offset=round(float(rng.uniform(-.015,.038)),4),
            load=round(float(rng.uniform(0.,2.25)),4))
        r=float(rng.choice([3.5,4.,4.4,4.8,5.2,6.5,7.5]))
        secs=float(rng.choice([8.,10.,12.,14.,18.,22.]))
        opt=dict(lag=int(rng.choice([0,1,3,5,6,8,10,13,15])),
            noise=round(float(rng.uniform(0.,.0034)),6),seed=seed+991*i)
        yield 'p%d'%i,t,r,secs,opt

def summarize(rows):
    for tag in rows[0]['records']:
        pairs=[(v['records'][tag],v['records']['base'])for v in rows[2:]]
        ok=[(a,b)for a,b in pairs if a is not None and b is not None]
        e=[abs(a[1]-.05)for a,b in ok]
        print(tag,'valid',len(ok),'positive',sum(a[1]>0. for a,b in ok),
            'mean and p90 y error',round(mean(e),6),round(float(np.quantile(e,.9)),6),
            'drift',*[round(mean(abs(a[k])for a,b in ok),6)for k in (0,2)],
            'highest and total above stock',*[sum(a[k]>b[k]+1.e-6 for a,b in ok)for k in (6,7)],
            'stalled intervals',sum(a[13]<=0 for a,b in ok),flush=True)

def review(ROOT,get,count):
    tag="first-eval";seed=4813003
    conf={'base':None,'posted':(prepare(),None)}
    for k in (0,907,345):
        v=get("precisionA",k);p=prepare();p['y']=np.array(v['y'])
        conf['study'+str(k)]=(p,v['g'])
    from controller_f import DEFAULTS
    conf['posted']=(conf['posted'][0],DEFAULTS)
    cases=list(suite(seed))[:count+2];rows=[]
    os.environ['HEADLESS_FIT']='0'
    with (ROOT/(tag+'.json')).open('x')as f:
        json.dump(dict(seed=seed,reference=get('digest','precisionA'),
          variants=list(conf),grid=[(key,asdict(t),r,sec,opt)for key,t,r,sec,opt in cases]),f,indent=2)
    begin=time.monotonic()
    with (ROOT/(tag+'.jsonl')).open('x')as f:
        for i,(name,env,idle,t,opts)in enumerate(cases):
            lab=Lab(env,settle=idle)
            result={k:metrics(lab,v,t,.05,opts)for k,v in conf.items()}
            sample=dict(name=name,records=result)
            print(json.dumps(sample,allow_nan=False,separators=(',',':')),file=f,flush=True)
            rows.append(sample)
            if i<2 or i%6==1:print(i+1,name,[round(v[1],5)if v else None for v in result.values()],round(time.monotonic()-begin,1),flush=True)
            del lab;gc.collect()
    summarize(rows)
