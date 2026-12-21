import matplotlib.pyplot as plt, numpy as np, json
from matplotlib.font_manager import FontProperties
from pathlib import Path
plt.rcParams['font.family']=FontProperties(fname=str(next(Path('/usr/share/fonts').rglob('NotoSansMonoCJK-VF.ttc')))).get_name()
plt.rcParams['axes.unicode_minus']=False
fig,axes=plt.subplots(1,2,figsize=(10,3.8))
for f,c,title in [('baseline','#ba5426','原版'),('installed','#007567','已安装版')]:
 d=json.load(open('test/'+f+'.json'))
 t=np.array([x[4] for x in d])
 axes[0].plot(np.arange(len(d))*100/len(d),np.sort(t),label=title,color=c,lw=2)
 axes[0].scatter([95],[np.percentile(t,95)],color=c)
axes[0].legend(loc='upper left');axes[0].set_xlabel('百分位 (%)');axes[0].set_ylabel('规划耗时 (ms)');axes[0].set_title('Jetson 离线回放 617 帧')
a=axes[1]
a.barh([0,1],[43,14],color=['#ba5426','#007567'],height=.45)
a.set_yticks([0,1],['原版','已安装版']);a.set_xlim(0,50)
for i,n in enumerate([43,14]):a.text(n+.6,i,str(n),va='center')
a.set_title('预测赶不上下一帧的次数');a.set_xlabel('按实录到达时间估算，额外开销 6 ms')
for a in axes:a.spines[['top','right']].set_visible(False)
fig.tight_layout();fig.savefig('delay.png',dpi=145)
