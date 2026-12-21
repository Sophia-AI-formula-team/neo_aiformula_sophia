from fast import *
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
import numpy as np
from pathlib import Path
font=fm.FontProperties(fname=str(next(Path('/usr/share/fonts').rglob('NotoSansCJK-Regular.ttc'),next(Path('/usr/share/fonts').rglob('NotoSansMonoCJK-VF.ttc')))))
plt.rcParams['font.family']=font.get_name()
plt.rcParams['axes.unicode_minus']=False
t0=round(ranges[-1][0])-52+62
assert fmt(t0).startswith('15:21:02.')
fig,(ax,b)=plt.subplots(2,1,figsize=(10,4.7),sharex=True,gridspec_kw={'height_ratios':[2.5,1.2]})
def rel(t):return (t-t0*1e9)/1e6
events=[d for d in a if -300<rel(d['received_ns'])<1000 and d['result']=='accepted']
xs=np.arange(0,800)
age=[x-rel(max(d['capture_ns'] for d in events if rel(d['received_ns'])<=x)) for x in xs]
ax.plot(xs,age,c='#13589a',lw=2,label='上次接收的指令所用画面年龄')
ax.axhline(300,c='#cc3d25',ls='--',label='300 ms 切零线')
ax.set_ylabel('毫秒')
ax.set_ylim(90,448);ax.legend(loc='upper right',frameon=False,fontsize=9,ncol=2)
ax.set_title('15:21:02   |   画面过期时，控制输出短暂归零',loc='left',weight='bold')
for i,j in zip(o,o[1:]):
 x=rel(i['stamp_ns']);y=rel(j['stamp_ns'])
 if y<0 or x>800:continue
 if i['zero']:ax.axvspan(x,y,color='#f7b39e',alpha=.35)
 b.fill_between([x,y],[0,0],[1,1],color='#f7b39e' if i['zero'] else '#197768')
 if y-x>90:b.text((max(x,0)+min(y,800))/2,.49,'零指令' if i['zero'] else '非零',color='black' if i['zero'] else 'white',ha='center',va='center')
b.set_ylim(0,1);b.set_yticks([]);b.set_ylabel('软件输出');b.set_xlim(0,800);b.set_xlabel('距 15:21:02.000 的时间（毫秒）')
for w in (ax,b):w.spines[['right','top']].set_visible(False)
fig.tight_layout();fig.savefig('timing.png',dpi=135)
fig,ax=plt.subplots(figsize=(6.4,4.3))
z=np.array(l[-1]['trail'])
for i,j in zip(z,z[1:]):ax.plot([i[0],j[0]],[i[1],j[1]],color='#1264af' if j[2] else '#ca7628',lw=2)
ax.scatter(*z[0,:2],color='black');ax.scatter(*z[-1,:2],color='#bd3031')
ax.text(0,4,'Start');ax.text(*z[-1,:2]+[0,4],'End')
ax.set_aspect('equal');ax.set_ylim(-25,42);ax.grid(alpha=.18);ax.set_xlabel('x (m)');ax.set_ylabel('y (m)')
ax.set_title('15:16   |   建图模块记录的轨迹（蓝色自动，橙色手动或暂停）',fontsize=11)
fig.tight_layout();fig.savefig('map.png',dpi=130)
print(fmt(l[-1]['capture_ns']),len(l),l[-1]['distance'],z[-1],l[-1]['gaps'],C(x['stage']for x in l))
