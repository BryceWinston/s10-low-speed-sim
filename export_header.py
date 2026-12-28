"""Rebuild the offline coefficients header; no deployment or network access."""
from pathlib import Path
import sys,json,math
def render(version='offline-coefficients.json'):
    p=json.loads(Path(version).read_text())
    assert p['dt']==.02 and p['version']==1
    axes=['y','yn','r','rn']
    q=p['coefficients']
    assert set(q)==set(axes)
    assert all(len(row)==54 and all(math.isfinite(v)for v in row)for row in q.values())
    vec=lambda ar:'{'+', '.join(format(x,'.17g') for x in ar)+'}'
    return ('''// Generated from the JSON values for reproducible simulation.
#pragma once
namespace s10study {
constexpr double coefficients[4][54]={
    '''+',\n    '.join(vec(q[k])for k in axes)+'''
};
constexpr double leftGain[8]='''+vec(p['y_feedback'])+''';
constexpr int stopAt[4]='''+vec([p['brake_frames'][k]for k in axes])+''';
}
''')
if __name__=='__main__':
    text=render()
    dest=Path('motion_coefficients.hpp')
    if '--verify'in sys.argv:
        assert dest.read_text(encoding='utf8')==text
    else:dest.write_text(text,encoding='utf8')
    print('verified four sets of 54 simulated motion coefficients')
