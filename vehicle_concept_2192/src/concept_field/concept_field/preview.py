"""只读自建图和当前感知。把已观测占用带转成提前换线的软目标。"""
import numpy as np
def advise(m,p,width,half,audit):
 zones=m.map.get('history_zones',())
 if not zones:return
 lo,hi=-width[0]+half,width[1]-half
 speed=max(m.body_v,1.)
 limits=m.plan['used_profile'];left,right=limits['limits']
 # 横移一次、回正一次的最短时间近似。滞后取自当前试车结果。
 acc=speed*max(.03,min(abs(left),abs(right)))
 lead=speed*(2*np.sqrt((hi-lo)*.5/acc)+limits['tau'])
 c,b,k=p.preference[0]
 target,pace=p.time_target
 ahead=np.arange(len(target))
 active=[]
 for s,y0,y1,hits in zones:
  dist=(s-m.phase+.5*m.length)%m.length-.5*m.length
  if dist<-speed*limits['tau'] or dist>lead+ahead[-1] or y1<lo or y0>hi:continue
  active.append((dist,y0,y1))
 if not active:return
 # 在相同的响应距离内合并障碍区间，对剩下可以通过的横向走廊求有效余量。
 dist=min(z[0]for z in active)
 free=[(lo,hi)]
 for z,l,r in active:
  if z>dist+lead/2:continue
  free=[(a,b)for x,y in free for a,b in [(x,min(l,y)),(max(r,x),y)]if b>a]
 if not free:return
 # 宽度相近的走廊，倾向与原计划更接近的那个。
 aim=np.interp(dist,ahead,target)
 a,b=max(free,key=lambda q:q[1]-q[0]-abs(.5*sum(q)-aim)*.5)
 goal=.5*(a+b)
 # 平滑引入和淡出。只影响排序，本帧仍要通过原白盒和停车检查。
 confidence=float(np.clip(audit.get('alpha',0.),0.,1.))
 w=confidence*np.clip((lead-dist+ahead)/(lead*.5),0.,1.)*np.clip(1.+dist/(speed*limits['tau']),0.,1.)
 if not np.any(w):return
 p.time_target=target+(goal-target)*w,pace
 p.approach=(float(goal),float(np.interp(min(lead/2,p.x[-1]),ahead,w)))
 audit['advice']=[float(dist),float(goal),float(lead),p.approach[1]]
