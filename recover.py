"""Rebuild the final parameter file from the recorded design studies."""
from pathlib import Path
import gzip,json,sys,numpy as np
from controller_f import DEFAULTS,STOP_FRAMES
from axis_map import reflect
def history(tag):
    with gzip.open(Path('search')/(tag+'.jsonl.gz'),'rt')as f:
        return [json.loads(l)for l in f]
def best(tag):return min(history(tag),key=lambda a:a['cost'])
def recover():
    v={a:np.asarray(best(log)['p'])for a,log in zip(('y','yn','r','rn'),('cY','cN','cR','cL'))}
    # Reflection about the fore/aft plane improved turn consistency.
    v['r']=reflect(v['rn'],'x')
    before={k:x.tolist()for k,x in v.items()}
    assert before==json.loads(Path('search/initial.json').read_text(encoding='utf8'))
    choice=best('finalists')
    chosen=next(q for name in ('thermal1','thermal2') for q in history(name)if q['p']==choice['p'])
    assert chosen['axis']=='y'
    v['y']=np.asarray(chosen['p'])
    final={k:x.tolist()for k,x in v.items()}
    assert final==json.loads(Path('trialD.json').read_text(encoding='utf8'))
    finalfile=json.loads(Path('offline-coefficients.json').read_text(encoding='utf8'))
    assert final==finalfile['coefficients']and finalfile['brake_frames']==STOP_FRAMES and list(DEFAULTS)==finalfile['y_feedback']
    print('PASS recovered four motion profiles. Selected left-translation trial',chosen['i'])
    return final
if __name__=='__main__':
    if not __debug__:raise RuntimeError('Enable Python assertions')
    recover()
