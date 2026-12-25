"""用本车观测建立完成圈档案。路径为相对自建道路分隔线的横移。"""
import numpy as np
from .road_memory import smooth

def observe(m,d):
 # 同一时间戳只记一次；无可靠路面时保留时间，不填虚假位置。
 from .swept import collect
 collect(m,d)
 h=m.audit
 if not m.tape or m.tick>m.tape[-1][0]:
  v=m.view;a=v.get('adjacent')
  valid=bool(h.get('valid') and a and 'fit' in v and a['age']<=.25 and a['observed_m']>3)
  c,b,_=v['fit'] if valid else (0.,0.,0.)
  clean=valid and d is not None and not d.seen and d.reason=='ok' and not (d.report or {}).get('avoid')
  m.tape.append((m.tick,m.arc,-c/np.hypot(1,b),float(valid),float(clean),m.body_v))
def finish(samples,L,n,t0,t1,s0):
 p=np.array(samples,float)
 # 起点和终点均是本车重识别的道路截面，前后插值，不引入仿真计时线。
 section=p[(p[:,0]>=t0-1.e-5)&(p[:,0]<=t1+1.e-5)]
 if len(section)<2 or t1<=t0:return None
 s=section[:,1]-s0
 distance=s[-1]
 if not .8*L<distance<1.2*L:return None
 ds=L/n
 bins=np.floor(n*s/distance+.5).astype(int)%n
 line=np.zeros(n);ok=np.zeros(n,bool);use=np.zeros(n,bool);hits=np.zeros(n,int)
 for i in range(n):
  r=section[bins==i];rows=r[r[:,3]>0]
  hits[i]=len(rows)
  if not len(rows):continue
  line[i]=np.median(rows[:,2]);ok[i]=True
  use[i]=len(rows)>=2 and np.mean(r[:,4])>.75
 # 禁止把绕行位置写成下一圈的固定走法。保留原始横移供审查。
 if ok.sum()<n/2:return None
 return dict(seconds=float(t1-t0),start=float(t0),end=float(t1),length=float(distance),
             measured=line,valid=ok,clean=use,samples=hits)
def choose(mem,seed,lo,hi,quality,L,profile,assess,trial):
 # 将历史实跑轨迹投影到今天可见的走廊。只学可重复的曲线，不学短暂反打。
 n=len(seed);ds=L/n;limits=profile['usable'];V=limits['ceiling']
 spread=max(ds,V*(limits['drive_tau']+limits['tau']))
 library=[];records={}
 for item in mem:
  clean=item['clean'].astype(float)
  # 位置先低通再约束到当前边界，缺测与交通段以当前可行计划作锚。
  w=smooth(clean,spread/ds)
  raw=smooth(item['measured']*clean,spread/ds)/np.maximum(w,.05)
  trust=np.clip(w*quality,0,1)
  # 基准为当时执行的整圈计划，规避把其瞬时横向误差再次放大。
  anchor=item['command']
  if anchor is None:anchor=seed
  recover=np.clip(smooth((raw-anchor)*trust,spread/ds)+anchor,lo,hi)
  estimate=assess(recover)
  if 'at_capture' not in item:item['at_capture']=estimate['time']
  records[item['id']]=dict(real=item['seconds'],current=estimate['time'],support=float(clean.mean()),capture=item['at_capture'],corrected=item['seconds']+estimate['time']-item['at_capture'])
  library.append((item,recover,estimate,trust))
 if not library:return trial,None
 quickest=min(library,key=lambda a:a[0]['seconds'])
 # 同一车况下实跑最短者优先。原动力学的时间预测差从记录中扣除，再加入当前重算值。
 def adjust(q):
  item,_,est,_=q
  return item['seconds']+est['time']-item['at_capture']
 owner,curve,projection,trust=min(library,key=adjust)
 ref=owner['command']
 # 首圈没有整圈驾驶参考，还不能估计跟踪差。记录实跑线、等待有实测的闭图圈后再使用跟踪校正。
 summary=dict(fastest=quickest[0]['id'],selected=owner['id'],laps=records,model_time=projection['time'],
              actual=owner['seconds'],projected=curve,applied=False)
 if ref is None:return trial,summary
 original=trial['line'];base=assess(np.clip(ref,lo,hi))
 # 只在无障碍的观测中估计旧参考与实跑的慢偏差。

 # 估计器的分辨率取同一参考和实跑曲线在当前动力学下的整圈计时差。
 # 未显示出足够优势的新路线在低可信处仍由新几何主导。
 uncertainty=abs(projection['time']-base['time'])


 # 把实跑线与新路线作连续插值，再用当前动力学重算。拒绝插值导致的突变弯或过慢路线。
 from scipy.optimize import minimize_scalar
 def candidate(a):
  line=np.clip(original+a*(curve-original),lo,hi)
  return assess(line)
 def risk(a):
  value=candidate(a)
  return value['time']+uncertainty*(1-a)**2
 # 计入跟踪风险；端点也必须比较。
 opt=minimize_scalar(risk,bounds=(0.,1.),method='bounded',options={'xatol':.01})
 w=min((0.,float(opt.x),1.),key=risk)
 picked=candidate(w)
 summary.update(applied=bool(w>0),weight=w,uncertainty=uncertainty,forecast_before=trial['time'],
                forecast_after=picked['time'],mean_shift=float(np.mean(abs(picked['line']-original))))
 return picked,summary
