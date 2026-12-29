"""Re-create the synthetic approach conditions from the stated seeds."""
from pathlib import Path
import json,sys
from screen_response import generate
groups={
    'history':[('old','nominal',122,897521),('tuning','extended',182,5072213)],
    'validation':[('new-nominal','nominal',168,701505),('new-wide','extended',212,9285023)],
    'flat':[('flat','flat',52,861003)]
}
def draw(tag):
    parts=groups[tag];conditions=[];names=[]
    for label,kind,n,seed in parts:
        names.append([label,n]);conditions.extend(generate(n,seed,kind))
    return json.loads(json.dumps(dict(sets=names,conditions=conditions),allow_nan=False))
if __name__=='__main__':
    if not __debug__:raise RuntimeError('Leave assertions enabled')
    area=Path(sys.argv[1]).resolve()if len(sys.argv)>1 else Path(__file__).resolve().parent/'inputs'
    for tag in groups:
        actual=json.loads((area/(tag+'.json')).read_bytes())
        expected=draw(tag)
        assert actual==expected,tag
        print(tag,'matched',len(actual['conditions']))
