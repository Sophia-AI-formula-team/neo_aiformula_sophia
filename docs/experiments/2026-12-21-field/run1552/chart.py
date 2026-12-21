from fast import *
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
import numpy as np
from pathlib import Path
font=fm.FontProperties(fname=str(next(Path('/usr/share/fonts').rglob('NotoSansCJK-Regular.ttc'),next(Path('/usr/share/fonts').rglob('NotoSansMonoCJK-VF.ttc')))))
plt.rcParams['font.family']=font.get_name()
plt.rcParams['axes.unicode_minus']=False
fig,axes=plt.subplots(2,1,figsize=(10,6.1),layout='constrained')
ax,b=axes
T=int(ranges[2][0])+1
D=[x for x in a if T<=x['received_ns']*1e-9<T+3 and x['result']=='accepted']
ax.step([x['received_ns']*1e-9-T for x in D],[x['yaw_rps'] for x in D],where='post',label='已接收的转向请求',color='#165492',lw=2)
ss=[x for x in s if x['valid'] and T<=x['gyro_source_ns']*1e-9<T+3]
ax.plot([x['gyro_source_ns']*1e-9-T for x in ss],[x['gyro'] for x in ss],label='实测角速度',color='#e97820',lw=1.8)
ax.axvspan(1.282,1.555,color='#da9232',alpha=.16)
ax.set_title('第三段自动   |   没有切零时，转向请求也会快速反向',loc='left')
ax.set_xlabel('距 15:56:46 的秒数');ax.set_ylabel('角速度 (rad/s)');ax.axhline(0,lw=.6,c='gray')
T=int(ranges[3][0])+3
D=[x for x in a if T-1<=x['received_ns']*1e-9<T+15 and x['result']=='accepted']
X=np.arange(0,14,.002)
ix=np.searchsorted([x['received_ns']*1e-9-T for x in D],X,side='right')-1
Y=(X-np.array([x['capture_ns']*1e-9-T for x in D])[ix])*1000
b.plot(X,Y,label='上条已接收指令的画面年龄',lw=1,color='#165492')
b.axhline(300,color='#b71929',ls='--',lw=1)
for x,y in zip(o,o[1:]):
 if x['why']=='waiting_fresh_auto' and x['zero']:b.axvspan(x['stamp_ns']*1e-9-T,y['stamp_ns']*1e-9-T,color='#bd3320',alpha=.45)
b.set_xlim(0,14);b.set_ylim(80,500)
b.set_title('第四段自动   |   31 次等帧切零（红色），画面年龄达到 300 ms',loc='left')
b.set_xlabel('距 15:56:58 的秒数');b.set_ylabel('毫秒')
for h in axes:
 h.spines[['top','right']].set_visible(False);h.grid(alpha=.13);h.legend(loc='upper right',ncol=2,fontsize=9,frameon=False)
fig.savefig('control.png',dpi=140)
fig,ax=plt.subplots(figsize=(9,5.2),layout='constrained')
z=np.array(l[-1]['trail']);q=np.array(l[-1]['sections'])
ax.plot(*z[:,:2].T,lw=2.2,color='#80909f',label='累计行驶轨迹')
ax.scatter(*q[:,:2].T,s=6,c='#077966',label='已记录道路截面中心')
for pos,c,lab,offset in [(z[0],'#1b334f','里程起点',(4,-16)),(z[-1],'#b42527','终点',(-36,-7)),(q[0],'#a4610a','首个截面',(9,10))]:
 ax.scatter(*pos[:2],s=55,color=c,zorder=5);ax.annotate(lab,pos[:2],xytext=offset,textcoords='offset points',color=c)
ax.set_aspect('equal');ax.margins(.14);ax.grid(alpha=.17);ax.set_xlabel('x (m)');ax.set_ylabel('y (m)')
ax.set_title('15:52 场次   |   轨迹里程 327.95 m，首次记录道路截面时已行驶 132.14 m',loc='left',fontsize=12)
ax.legend(loc='lower center',bbox_to_anchor=(.5,-.32),ncol=2,frameon=False)
fig.savefig('map.png',dpi=140)
