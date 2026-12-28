from thermal_fit import *
items=sorted([json.loads(l)for l in Path("fsh.jsonl").read_text().splitlines()],key=lambda q:q['cost'])
p=prepare();lab=Lab();c=vector('y')
with Path("finalists.jsonl").open("x")as f:
    for entry in items[:12]:
        p['y']=np.asarray(entry['p'])
        loss,r=compact(lab,p,60.,c)
        me=entry['results'][0]
        okay=r['hot_joint']<32.8 and abs(me['vy']-.05)<.003 and abs(me['yaw'])<.002 and not r['fallen']
        score=entry['cost']+loss*.22+abs(r['turn'])*1.5+abs(r['dx'])*.5+abs(r['dy']-3)*.65+int(not okay)*5
        print(json.dumps(dict(i=entry['i'],source=entry['source'],p=entry['p'],test=r,fit=entry['cost'],cost=score)),file=f,flush=True)
        print(entry['i'],entry['source'],round(score,4),np.round([r[k]for k in ('dx','dy','turn','heat_proxy','hot_joint')],4),flush=True)
