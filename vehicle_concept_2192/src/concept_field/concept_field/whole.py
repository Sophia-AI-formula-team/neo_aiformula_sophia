"""赛时只用车内观测的闭合中心线。整圈重新积分包含几何修正、可见距离及转向限制。"""
import numpy as np
from .road_memory import smooth
from .capacity import sample as measure,evaluate
def select(m,old,sol,seed,correct,cap,L,profile,records):
 limits=profile['usable']
 c=m['center'];n=m['normal'];h=L/len(c);V=limits['ceiling']
 rm,rp=limits['limits'];tau=profile['tau'][0];ty=limits['tau'];brake=profile['brake']
 # 全部候选使用相同平滑中线与驾驶包络，目标横移以实际中线为基准。
 a=smooth(c,3.6/h,axis=0)
 shift=((a-c)*n).sum(1)
 def assess(line):
  p=a+n*(line-shift)[:,None];d=np.roll(p,-1,0)-p;length=np.linalg.norm(d,axis=1)
  yaw=np.arctan2(d[:,1],d[:,0]);z=yaw-np.roll(yaw,1)
  curv=np.arctan2(np.sin(z),np.cos(z))/(.5*(length+np.roll(length,1))).clip(.01)
  speed,local=evaluate(length,curv,limits,cap)
  return dict(line=line,pace=speed,curve_pace=local,length=float(sum(length)),time=float(np.sum(2*length/(speed+np.roll(speed,-1)).clip(.05))),k=curv)
 paths=dict(incumbent=seed,geometry=sol['line'],feedback=correct)
 evaluation={k:assess(v)for k,v in paths.items()}
 # 在线车况不确定时按整圈预测时间比较，不在相邻路段任意拼接。
 rank={k:v['time']for k,v in evaluation.items()}
 winner=min(rank,key=rank.get)
 chosen=evaluation[winner]
 from .lap_record import choose
 lim=np.maximum(0.,m['common']-m['reserve'])*m['quality']
 from .swept import bounds
 lo,hi=bounds(m,L)
 chosen,experience=choose(records,seed,lo,hi,m['quality'],L,profile,assess,chosen)
 return dict(**chosen,experience=experience,view_limit=cap,geometry_line=sol['line'],turn_limits=[rm,rp],times=rank,winner=winner,used_profile=limits)
