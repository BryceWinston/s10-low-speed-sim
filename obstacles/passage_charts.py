"""Render two fixed-scale SVG charts from the published validation table.
Python standard library, no remote resources or scripting inside the figures.
"""
from pathlib import Path
import csv,sys,math,statistics
from html import escape
INK='#183149';GRAY='#53697e';GRID='#dce4e7';TEAL='#0c7168';BLUE='#2979af';ROSE='#b45137';PALE='#e3e8ec'
def f(v):return f'{v:.2f}'.rstrip('0').rstrip('.')
class Sheet:
    def __init__(self,height,title,context):
        self.out=[f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1080 {height}" width="1080" height="{height}" role="img">',
          '<title>'+escape(title)+'</title>','<desc>'+escape(context)+'</desc>',
          '<g font-family="Arial, Helvetica, sans-serif">']
        self.box(0,0,1080,height,'#ffffff')
        self.text(47,40,'S10   /   MUJOCO 3.4.0      •      OFFLINE VALIDATION',16,TEAL,'start',700)
        self.text(47,88,title,32,INK,'start',700)
        self.text(47,122,context,18,GRAY)
    def box(self,x,y,w,h,c):
        if w>0 and h>0:self.out.append(f'<rect x="{f(x)}" y="{f(y)}" width="{f(w)}" height="{f(h)}" fill="{c}"/>')
    def dot(self,x,y,r,c):
        self.out.append(f'<circle cx="{f(x)}" cy="{f(y)}" r="{f(r)}" fill="{c}" opacity="0.66"/>')
    def text(self,x,y,s,sz=16,color=INK,anchor='start',weight=400):
        self.out.append(f'<text x="{f(x)}" y="{f(y)}" text-anchor="{anchor}" font-size="{sz}" font-weight="{weight}" fill="{color}">{escape(str(s))}</text>')
    def legend(self,x,y,s,c):
        self.box(x,y-13,15,15,c);self.text(x+24,y,s,16)
    def save(self,file):
        with file.open('x',encoding='utf8',newline='\n')as g:g.write('\n'.join(self.out+['</g>','</svg>'])+'\n')
def load(file):
    data=list(csv.DictReader(file.open(encoding='utf8')))
    a=[x for x in data if x['method']=='reference']
    b=[x for x in data if x['method']=='cpp']
    assert len(a)==len(b)==380
    for i,(x,y)in enumerate(zip(a,b)):
        assert x['row']==y['row']==str(i) and x['height_m']==y['height_m']
        for v in (x,y):assert v['cleared'] in ('True','False')
    return list(zip(a,b))
def panel(rows,root):
    def success(a):return a['cleared']=='True'
    def label(x,y):return 0 if success(x)and success(y)else 1 if success(y)else 2 if success(x)else 3
    count=[sum(label(x,y)==k for x,y in rows)for k in range(4)]
    c0=count[0]+count[2];c1=count[0]+count[1]
    p=Sheet(816,'Step crossing after low-speed travel',
      f'{len(rows)} paired approaches. Factory passed {c0}, candidate passed {c1}. Every trial started with a +0.05 m/s request.')
    cols=[TEAL,BLUE,ROSE,PALE]
    for idx,(name,x)in enumerate(zip(['Both passed','Candidate only','Factory only','Neither passed'],[47,280,531,768])):
        p.legend(x,171,name+'  '+str(count[idx]),cols[idx])
    for x,t,a in [(47,'Height (mm)','start'),(260,'Outcome by share of approaches','start'),(911,'Factory','end'),(1026,'Candidate','end')]:
        p.text(x,224,t,16,GRAY,a,700)
    ranges=[(0,50),(50,65),(65,75),(75,80),(80,85),(85,90),(90,100),(100,110),(110,130)]
    checked=0
    for i,(lo,hi)in enumerate(ranges):
        part=[(x,y)for x,y in rows if lo<=round(float(x['height_m'])*1000,3)<hi]
        title=('< 50'if not lo else '≥ 110'if hi>120 else f'{lo} to < {hi}')
        cy=264+i*53
        p.text(47,cy+6,title,17)
        checked+=len(part)
        start=260
        for k in range(4):
            amount=sum(label(x,y)==k for x,y in part)
            length=535*amount/max(1,len(part))
            p.box(start,cy-14,length,28,cols[k])
            if length>32:p.text(start+length*.5,cy+6,amount,16,'#ffffff'if k!=3 else GRAY,'middle',700)
            start+=length
        for side,end in enumerate((911,1026)):
            win=sum(success(x[side])for x in part)
            p.text(end,cy+6,f'{win} / {len(part)}',18,TEAL if side else INK,'end',700 if side else 400)
    assert checked==len(rows)
    p.box(47,717,978,1,GRID)
    p.text(47,749,'A pass requires no simulated fall and forward travel beyond the far edge plus 0.46 m.',17,GRAY)
    p.text(47,780,'Sensors, loads and geometry vary within each height range. Bars are not a hardware success probability.',16,GRAY)
    p.save(root/'outcomes.svg')
def scatter(rows,root):
    p=Sheet(748,'Loads and body tilt on the same approaches',
      'One point per simulated approach. The diagonal marks parity. Values above the diagonal increased.')
    def which(a,b):
        if a['cleared']=='True' and b['cleared']=='True':return TEAL
        if a['cleared']!=b['cleared']:return BLUE if b['cleared']=='True'else ROSE
        return '#8897a5'
    for label,x,c in [('Both passed',47,TEAL),('Candidate only',259,BLUE),('Factory only',508,ROSE),('Neither passed',720,'#8897a5')]:
        p.legend(x,166,label,c)
    for group,(name,title)in enumerate([('hot_joint','Highest joint mean squared torque (N² m²)'),('peak_tilt','Peak tilt (degrees)')]):
        left=91+group*513;bottom=604;side=354
        p.text(left-44,218,title,20,INK,'start',700)
        vals=[(float(a[name]),float(b[name]),which(a,b))for a,b in rows]
        if group:vals=[(math.degrees(a),math.degrees(b),c)for a,b,c in vals]
        top=max(max(a,b)for a,b,_ in vals)
        step=5 if group else max(5,math.ceil(top/40)*10)
        ceiling=4*step
        while ceiling<top:step+=5;ceiling=4*step
        for i in range(5):
            u=left+side*i/4;v=bottom-side*i/4
            p.box(u,bottom-side,1,side,GRID);p.box(left,v,side,1,GRID)
            p.text(u,bottom+23,f(i*step),15,GRAY,'middle')
            p.text(left-8,v+5,f(i*step),15,GRAY,'end')
        p.text(left,bottom-side-9,'Candidate',15,GRAY)
        p.text(left+side,bottom+47,'Factory',15,GRAY,'end')
        p.out.append(f'<path d="M{left} {bottom} l{side} -{side}" stroke="{INK}" stroke-width="1.3" stroke-dasharray="5 4"/>')
        for a,b,c in vals:p.dot(left+side*a/ceiling,bottom-side*b/ceiling,3.1,c)
        number=sum(b>a+1.e-6 for a,b,c in vals)
        p.text(left-44,680,f'Higher in {number} of {len(vals)} trials',18,INK,'start',700)
    p.text(47,723,'The maximum may be on different joints. Torque is a load proxy only. Temperatures were not measured.',17,GRAY)
    p.save(root/'loads.svg')
if __name__=='__main__':
    folder=Path(sys.argv[2])
    folder.mkdir(exist_ok=False)
    data=load(Path(sys.argv[1]))
    panel(data,folder);scatter(data,folder)
