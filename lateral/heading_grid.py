from held import *
CHOICES=[(0.1, 0.21, 0.019, 0.012, 0.0), (0.24, 0.21, 0.019, 0.015, 0.0), (0.44, 0.21, 0.019, 0.017, 0.0), (0.6, 0.21, 0.016, 0.018, 0.0007), (0.32, -0.08, 0.021, 0.014, 0.0), (0.16, 0.0, 0.027, 0.016, 0.0004), (0.29, 0.44, 0.02, 0.012, 0.0002), (0.32, 0.21, 0.032, 0.016, 0.0002), (0.7, 0.05, 0.021, 0.015, 0.0004), (0.2, 0.3, 0.013, 0.014, 0.0003)]
def points(seed):
    yield Terrain(),4.,{}
    yield Terrain(load=1.8,damping=.92,friction=1.03),4.,dict(lag=8,noise=.0015,seed=seed)
    rng=np.random.default_rng(seed)
    for i in range(16):
        t=Terrain(load=round(float(rng.uniform(0.,2.0)),3),friction=round(float(rng.uniform(.63,1.23)),4),
           damping=round(float(rng.uniform(.88,1.14)),4),inertia_offset=round(float(rng.uniform(-.015,.04)),5))
        yield t,float(rng.choice([3.6,4.,4.8,6.4])),dict(noise=round(float(rng.uniform(0.,.0029)),5),lag=int(rng.choice([0,1,3,5,8,10,15])),seed=seed+121*i)
def compare(records):
    for label in records[0]['data']:
        z=[v['data'][label] for v in records if v['data'][label]]
        if not z:continue
        result=[mean(abs(v['rate'][k]-goal)for v in z)for k,goal in enumerate([0,.05,0])]
        trajectory=[mean(v['track'][k]for v in z)for k in range(3)]
        limits=[mean(v['rate'][k]for v in z)for k in (3,4,5,6,9)]
        print(label,len(z),np.round(result,5),np.round(trajectory,4),np.round(limits,4),flush=True)

def run(BASE,get):
    tag="heading";ix=1119
    start=time.monotonic();r=get("balanceB",ix);p=prepare();p["y"]=np.asarray(r["y"]);q=r["g"];records=[]
    with (BASE/(tag+'.jsonl')).open('x')as f:
        for i,(terrain,idle,opt)in enumerate(points(377149)):
            sec=60. if i==0 else 22.
            lab=Lab(terrain,settle=idle)
            data={'fixed':features(lab,GainTrial(lab.net,p,'y',q),sec,opt)}
            for j,v in enumerate(CHOICES):data[str(j)]=features(lab,DriftGuard(lab.net,p,q,v),sec,opt)
            row=dict(i=i,setup=asdict(terrain),args=opt,sec=sec,idle=idle,data=data)
            records.append(row)
            print(json.dumps(row,allow_nan=False),file=f,flush=True)
            print('passed',i+1,'of 18',round(time.monotonic()-start,1),flush=True)
            del lab;gc.collect()
    compare(records)
