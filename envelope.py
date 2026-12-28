"""Examine the trade-off between stride demand and peak joint effort."""
from crosscheck import *
from evolution import Balance
class Limited(Candidate):
    lo=.064;hi=.060
    def command(self,x):
        q=Balance.command(self,x)
        if self.which in ('y','yn'):
            q[7]=float(np.clip(q[7],-self.lo,self.hi))
        return q
def examine(target):
    coeff=json.loads(Path('offline-coefficients.json').read_text())
    p={k:np.array(v)for k,v in coeff['coefficients'].items()}
    original=list(map(json.loads,Path('results/eval-linearity.jsonl').read_text().splitlines()))
    cases=[r for r in original if r['axis'] in ('y','yn') and abs(r['command'][1])>.05]
    cases.extend([q for q in map(json.loads,Path('results/eval-directions.jsonl').read_text().splitlines())if q['axis']in ('y','yn')])
    lab=Lab()
    with Path(target+'.jsonl').open('x')as store:
        for bound in (.055,.057,.059,.061,.063,.065,.068):
            Limited.lo=Limited.hi=bound
            for z in cases:
                settings=Limited(lab.net,p)
                result=lab.test(z['command'],z['seconds'],control=settings,stop=3.)
                b=z['base']
                rec=dict(bound=bound,y=z['command'][1],m=result,ratio=result['heat_proxy']/b['heat_proxy'],high=result['hot_joint']/b['hot_joint'])
                print(json.dumps(rec),file=store,flush=True)
                print(bound,z['command'][1],round(result['vy'],4),round(rec['ratio'],3),round(rec['high'],3),flush=True)
if __name__=='__main__':examine(sys.argv[1])
