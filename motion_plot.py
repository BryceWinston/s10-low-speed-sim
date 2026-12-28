"""Optional trajectory figure from the six archived runs. Pure local file IO."""
from pathlib import Path
import json,csv,sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.lines import Line2D
import numpy as np
def draw(root):
    target=Path(root)/'results'
    rows=list(csv.DictReader((target/'trajectory.csv').open()))
    obj={r['name']:r for r in map(json.loads,(target/'eval-directions.jsonl').read_text().splitlines())}
    names=set(f.name for f in fm.fontManager.ttflist)
    font=next((f for f in ('Microsoft YaHei','Noto Sans CJK SC','WenQuanYi Micro Hei','SimHei')if f in names),None)
    def txt(zh,en):return zh if font else en
    ink='#152f38';light='#60757d';teal='#007e6e';amber='#c45125';line='#dae3e3';pap='#f6f9f7'
    plt.rcParams.update({'font.family':font or 'DejaVu Sans','axes.unicode_minus':False,
                         'text.color':ink,'xtick.color':light,'ytick.color':light})
    fig=plt.figure(figsize=(14.4,7.65),facecolor='white')
    put=fig.text
    put(.054,.915,txt('S10 低速指令响应','S10 low-speed response'),size=23,weight='bold')
    put(.054,.853,txt('MuJoCo 配对仿真   /   每次仅给一个方向 0.05 指令，持续 10 秒，随后 3 秒回零','Paired MuJoCo trials   /   One 0.05 command for 10 s, followed by 3 s at zero'),size=12.7,color=light)
    put(.945,.928,txt('仅仿真 · 未经实机验证','SIMULATION ONLY'),ha='right',size=11.7,weight='bold',color=teal)
    handles=[Line2D([0],[0],color=c,lw=w,ls=s,label=l) for c,w,s,l in [
        (teal,2.6,'-',txt('候选控制器','Candidate')),(amber,2.1,'-',txt('原厂基线','Factory')),
        (light,1.4,'--',txt('理想轨迹','Target'))]]
    fig.legend(handles=handles,ncol=3,loc='upper right',bbox_to_anchor=(.956,.894),frameon=False,fontsize=11.7,columnspacing=1.35,handlelength=1.9)
    for i,(axis,k,m,zh,en,unit) in enumerate([
        ('x','dx_m','vx','前进位移','Forward displacement','m'),('y','dy_m','vy','横向位移','Lateral displacement','m'),('r','heading_rad','yaw','偏航角变化','Yaw change','rad')]):
        left=.059+i*.314
        put(left,.757,txt(zh,en)+'  ('+unit+')',size=14.4,weight='bold')
        ax=fig.add_axes([left,.358,.2555,.35])
        ax.axvspan(10,13,color='#ecf2ef')
        ax.axhline(0,color='#b4c4c6',linewidth=1)
        ax.grid(axis='y',color='#e2eae8',linewidth=.8)
        ax.plot([0,10,13],[0,.5,.5],lw=1.45,ls=(0,(3.5,2.7)),color=light)
        for version,col,wd in [('base',amber,1.8),('adapt',teal,2.)]:
            p=[r for r in rows if r['axis']==axis and r['version']==version]
            assert len(p)==650
            ax.plot([0.]+[float(r['time_s'])for r in p],[0.]+[float(r[k])for r in p],color=col,lw=wd)
        ax.set_xlim(0,13);ax.set_ylim(-.125,.605)
        ax.set_xticks([0,2,4,6,8,10,13]);ax.set_yticks([-.1,0,.1,.2,.3,.4,.5,.6])
        ax.tick_params(axis='both',labelsize=10,length=0,pad=5)
        ax.text(11.5,.556,txt('回零','Stop'),size=9,ha='center',color=light)
        ax.set_xlabel(txt('时间（秒）','Time (s)'),size=10.4,labelpad=6,color=light)
        for sp in ax.spines.values():sp.set_visible(False)
        r=obj[axis]
        put(left,.231,txt('目标轴均速','Mean speed'),size=10.8,color=light)
        put(left+.255,.229,f"{r['adapt'][m]:.4f} {unit}/s",size=15.1,weight='bold',color=teal,ha='right')
        put(left,.182,txt('原厂均速','Factory speed'),size=10.8,color=light)
        put(left+.255,.181,f"{r['base'][m]:.4f} {unit}/s",size=12.2,color=amber,ha='right')
        put(left,.135,txt('力矩平方总指标比','Torque proxy ratio'),size=10.8,color=light)
        put(left+.255,.135,f"{100*r['heat_ratio']:.2f}%",size=12,ha='right')
    fig.add_artist(Line2D([.054,.949],[.102,.102],transform=fig.transFigure,lw=.9,color=line))
    put(.055,.048,txt('均速按整个 10 秒指令段计算。力矩指标为 16 路执行器均方力矩总和相对基线的比值，无法代表实测温度。',
                       'Speed is averaged over the full 10 s command. The torque proxy uses all 16 actuators. Physical joint temperatures were not measured.'),color=light,size=11)
    fig.savefig(target/'response.png',dpi=122,facecolor='white',metadata={'Software':'Matplotlib'})
    plt.close(fig)
if __name__=='__main__':draw(sys.argv[1]if len(sys.argv)>1 else '.')
