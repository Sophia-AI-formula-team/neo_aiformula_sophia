"""在车内自建图上记忆通过过的占用区间。仅约束下一圈参考建议，不修改白盒的当前判决。"""
import numpy as np
from .perception import BODY_W
def collect(m,d):
 if not d or not m.audit.get('valid'):return
 c,b,k=m.view['fit'];a=m.view['adjacent']
 if a['age']>.35 or m.map is not None and m.audit.get('match',0.)<.55:return
 for o in d.seen:
  if not (o.hits>=3 and o.strong and o.age<.15 and 2.<o.x<min(10.,m.view['depth'])):continue
  # 相机射线与道路法线相交。用纵向距离计算弧段，保留侧移在测量和短时外推内的范围。
  x=o.x;off=(o.y-c-x*(b+.5*k*x))/np.hypot(1.,b+k*x)
  if abs(off)>a['width'][int(off>0)]:continue
  s=(m.arc if m.map is None else m.phase)+x*np.hypot(1,b+.5*k*x)
  m.marks.append((s,off,o.radius,abs(o.vy),m.tick,m.arc))
def zones(rows,L,start=0.):
 if not rows:return []
 a=np.asarray(rows,float)
 a[:,0]=(a[:,0]-start)%L
 a=a[np.argsort(a[:,0])]
 # 最大无观测空隙为拆分点，不在跨起点处切断一个目标。
 gaps=np.diff(np.r_[a[:,0],a[0,0]+L])
 i=int(np.argmax(gaps))+1
 a[:i,0]+=L;a=np.roll(a,-i,axis=0)
 out=[]
 for g in np.split(a,np.where(np.diff(a[:,0])>2.)[0]+1):
  if len(np.unique(g[:,4]))<4 or np.ptp(g[:,5])<1.:continue
  lo,hi=np.quantile(g[:,1],[.1,.9])
  dt=1. # 一秒内侧移的余量，只用于赛前看不到的下一段风险排序
  pad=BODY_W+float(np.median(g[:,2]))+.12+dt*np.quantile(g[:,3],.85)
  out.append([float(np.median(g[:,0])%L),float(lo-pad),float(hi+pad),int(len(g))])
 return out
def bounds(m,L):
 lim=np.maximum(0.,m['common']-m['reserve'])*m['quality']
 low=-lim;high=lim.copy()
 h=L/len(lim)
 for s,left,right,count in m.get('history_zones',[]):
  near=np.abs((np.arange(len(lim))*h-s+L/2)%L-L/2)<max(h,2.)
  if not near.any():continue
  # 比较历史横扫区两边可留出的余量。堵死或证据矛盾时保留原走廊，当前扫描仍逐条复核。
  l=np.min(left-low[near]);r=np.min(high[near]-right)
  if max(l,r)<=0:continue
  if r>=l:low[near]=np.maximum(low[near],right)
  else:high[near]=np.minimum(high[near],left)
 return low,high
