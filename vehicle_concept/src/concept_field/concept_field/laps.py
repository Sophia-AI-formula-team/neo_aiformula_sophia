"""只使用已发生的路面观测、车速、角速度与传感器时间。所有更新只在参考层生效。"""
import time,math,copy,numpy as np
from concurrent.futures import ProcessPoolExecutor
from .time_teacher import TimedSurvey
from .update import Progress
from .road_memory import direction,wrap,smooth,unit,difference,normal
from .solver import optimize
from .whole import measure,select
from .lap_record import finish
from .swept import zones,bounds
from .perception import BODY_W
_pool=None
def warm():
 return True
def init():
 global _pool
 if _pool is None:
  _pool=ProcessPoolExecutor(max_workers=1)
  assert _pool.submit(warm).result(timeout=45)
def first(response,turns,measures,a,r,arc,observed):
 t=time.perf_counter()
 m=TimedSurvey(True,response);m.turn_samples=turns;m.measures=measures;m.arc=arc
 m.initial_observed=observed
 m.build(a,r)
 if m.map is None:return dict(fault=m.fault)
 return dict(grid=m.grid,length=m.length,map=m.map,phase=m.phase,s0=m.s0,s_at=m.s_at,cost=1000*(time.perf_counter()-t))
def revise(old,L,obs,perf,profile,bank,observed,spent):
 # 第二圈起重测截面。区分一拍内的重复像素和不同时刻的独立视点。
 tic=time.perf_counter();m=copy.deepcopy(old);n=len(m['line']);ds=L/n
 W=m['widths'].copy();Q=m['quality'].copy();valid=m['paired'].copy()
 y=np.zeros(n);ok=np.zeros(n,bool);dev=np.zeros(n);cnt=np.zeros(n,int)
 a=np.array(obs,dtype=float).reshape(-1,9)
 for j in range(n):
  b=a[a[:,0]==j]
  if len(b)<3 or np.ptp(b[:,1])<.45*ds:continue
  mid=np.median(b[:,2:],0);mad=np.median(np.abs(b[:,2:]-mid),0)
  if mad[0]>.24 or max(mad[1:3])>.28 or mad[3]>.09:continue
  y[j]=mid[0];dev[j]=mad[0];cnt[j]=len(b);ok[j]=True
 # 消除轮速积分的慢漂，只校正与相邻路段相比有差异的局部形状。
 den=smooth(ok.astype(float),max(2.,10/ds)).clip(.1)
 slow=smooth(y, max(2.,10/ds))/den
 residual=y-slow
 supported=ok&(np.abs(residual)<.55)&(np.roll(ok,1)|np.roll(ok,-1))
 paired=valid.copy();change=np.zeros(n)
 for j in np.where(supported)[0]:
  b=a[a[:,0]==j]
  width=np.median(b[:,3:5],0)
  conf=np.median(b[:,6])*np.exp(-dev[j]/.32)
  if conf<.45:continue
  if not valid[j] and not (ok[j-1]and ok[(j+1)%n]):continue
  rate=conf/(conf+Q[j]+.5)
  change[j]=rate*residual[j]
  W[j]+=rate*np.clip(width-W[j],-.45,.45)
  Q[j]=(1-rate)*Q[j]+rate*conf
  paired[j]=True
 filled=paired&~valid
 gaps=[]
 for lo,hi in m['gaps']:
  bins=(np.arange(n)*ds>=lo-ds/2)&(np.arange(n)*ds<=hi+ds/2)
  if not bins.any() or not np.all(paired[bins]):
   gaps.append((lo,hi));paired[bins]=valid[bins];Q[bins]=old['quality'][bins]
 filled=paired&~valid
 center=m['center']+m['normal']*smooth(change,1.)[:,None]
 front=unit(difference(center));side=normal(front)
 m.update(center=center,front=front,normal=side,quality=Q,widths=W,common=W.min(1),paired=paired,gaps=gaps)
 # 在自建图上累计每段用时，用下一段一并评估出口。只把可比较的干净通过加入最佳经验。
 p=np.asarray(perf,float);M=len(bank['time']);bins=L/M
 best=np.array(bank['time']);bestline=np.array(bank['line']);clean=np.zeros(M,bool)
 actual=np.full(n,np.nan); depth=np.full(n,np.inf)
 for j in range(n):
  rows=p[(p[:,0]==j)&(p[:,4]>0)]
  if len(rows)>=2:actual[j]=np.median(rows[:,2])
  rows=p[(p[:,0]==j)&(p[:,5]>0)]
  if len(rows)>=2:depth[j]=np.quantile(rows[:,5],.10)
 for j in range(M):
  rows=p[p[:,1]==j]
  # 用同一段实测秒数判断观察时间，保留原有绕行和定位筛选。
  clean[j]=len(rows)>0 and spent[j]>bins/4*.5 and np.mean(rows[:,3])<.08 and np.mean(rows[:,4])>.55
 scores=spent+np.roll(spent,-1)
 use=clean&np.roll(clean,-1)&(scores<best)
 best[use]=scores[use]
 ids=np.floor(np.arange(n)*M/n).astype(int)
 keep=use[ids]&np.isfinite(actual)
 bestline[keep]=actual[keep]
 oldplan=m['teacher'];rm,rp=profile['usable']['limits']
 lim=np.maximum(0,m['common']-m['reserve'])*Q
 # 只保留最近两次实际经过的视觉记录，防止旧摆位长期覆盖新观察。
 current=zones(observed,L)
 prev=old.get('last_seen',[])
 m.update(last_seen=current,history_zones=current+prev)
 lo,hi=bounds(m,L)
 seed=np.clip(oldplan['line'],lo,hi)
 sol=optimize(center,side,L,lo,hi,profile['usable']['ceiling'],rp,-rm,profile['tau'][0],profile['usable']['tau'],profile['usable']['brake'],seed,physical=profile['usable'])
 # 参考跟踪误差迭代。更慢的段向历史较快的实际线回撤，只在可比区允许改变目标。
 err=np.where(np.isfinite(actual),seed-actual,0.)
 feedback=np.where(use[ids],err,bestline-seed)
 feedback[~clean[ids]]=0
 evidence=np.clip(Q*paired,0,1)
 correction=smooth(feedback.clip(-m['reserve'],m['reserve']),max(1.,4*profile['tau'][0]/ds))
 target=np.clip(sol['line']+correction*evidence,lo,hi)
 # 观察到的短视野决定下一圈减速的上限。不能替代当帧安全检查。
 b=profile['brake'];span=np.maximum(0.,depth-.44)
 bound=np.sqrt((.30*b)**2+2*b*span)-.30*b
 # 仅让持续可复现的视野限制改变前馈，先在一个响应距离内向前看。
 bound=np.minimum(6.,bound)
 advance=max(1,int(round(profile['tau'][0]*6/ds)))
 cap=np.minimum.reduce([np.roll(bound,-k)for k in range(advance+1)])
 pace=np.minimum(sol['pace'],cap)
 # 读取上次和本次几何的差异时，不把未执行过的反馈后路径称为实测最快线。
 sol=select(m,oldplan,sol,seed,target,cap,L,profile,bank['records']);target=sol['line']
 m.update(teacher=sol,line=target)
 return dict(map=m,bank=dict(time=best,line=bestline,records=bank['records']),stats=dict(completed=bank['records'][-1] if bank['records'] else None,times=sol['times'],winner=sol['winner'],limits=sol['turn_limits'],rows=len(a),updated=int(np.count_nonzero(change)),filled=int(filled.sum()),gaps=len(gaps),delta_mm=float(np.mean(abs(smooth(change,1.)))*1000),changed_m=float(np.mean(np.abs(seed-target))),kept=int(use.sum()),clean=int(clean.sum()),bins=M,limited=int(sum(cap<4)),seconds=spent.tolist(),solve_ms=1000*(time.perf_counter()-tic)))
class Survey(TimedSurvey):
 def __init__(self,*a):
  super().__init__(*a);self.pending=None;self.version=0;self.obs=[];self.perf=[];self.fresh=None;self.failed=None;self.tape=[];self.marks=[]
 def build(self,a,r):
  if self.pending is None and self.map is None:
   self.response.survey_depth=list(getattr(self,'depth_history',[]))
   self.pending=_pool.submit(first,copy.deepcopy(self.response),list(self.turn_samples),list(self.measures),a.copy(),r,self.arc,list(self.marks))
   self.marks=[]
   self.submitted=self.last_t;self.initial_at=a[0,0]
 def push(self,t,v,r,view,footprint,turn_radius):
  self.fresh=None;self.view=view;self.tick=t
  if self.pending is not None and self.pending.done():
   job=self.pending;self.pending=None
   try:
    ans=job.result()
    if self.map is None:
     if 'fault'in ans:raise RuntimeError(ans['fault'])
     self.__dict__.update(ans);self.close_t=t;self.plan=self.map['teacher']
     self.bank=dict(time=np.full(max(10,round(self.length/14)),np.inf),line=self.map['line'].copy())
     # 以首次观测到的闭合截面为起点。把后台求解期间经过的距离归回后续一圈。
     begin=next(x[0] for x in self.tape if x[1]+1.e-6>=self.initial_at)
     item=finish(self.tape,self.length,len(self.grid),begin,self.submitted,self.initial_at)
     if item is not None:item.update(id='run1',command=None)
     self.bank['records']=[item] if item is not None else []
     self.tape=[x for x in self.tape if x[0]>=self.submitted]
     self.fresh=dict(solve_ms=ans['cost'],wait=t-self.submitted,completed=item)
    else:
     self.map=ans['map'];self.bank=ans['bank'];self.plan=self.map['teacher'];self.fresh=ans['stats']
    self.version+=1
   except Exception as e:self.failed=str(e)
  super().push(t,v,r,view,footprint,turn_radius)
  if self.fresh and self.version==1:self.audit.update(stage='close',closed=t,loop=self.length)
  self.audit.update(version=self.version,refresh=self.fresh,error=self.failed)
  if self.fresh:self.fresh['vehicle']=self.plan.get('used_profile')
 def record(self,d):
  a=d.report or {};m=self.map;v=self.view;h=self.audit
  j=round(self.phase*len(self.grid)/self.length)%len(self.grid)
  s=int(self.phase*len(self.bank['time'])/self.length)
  adj=v.get('adjacent');ok=bool(adj and 'fit'in v and adj['age']<.25 and max(adj['edge_age'])<.35 and h.get('match',0)>.55 and abs(h.get('tangent_error',9))<.22 and adj['observed_m']>3.)
  avoid=bool(a.get('avoid')or d.seen)
  offset=0.
  if ok:
   c,b,k=v['fit'];offset=-c/np.hypot(1.,b)
   if not avoid and d.reason=='ok':
    lateral=(self.xy+c*direction(self.yaw+math.pi/2)-m['center'][j])@m['normal'][j]
    w=np.array(adj['width']);unc=adj['radius']+.12*np.array(adj['edge_age'])
    self.obs.append((j,self.arc,lateral,*(w-unc-BODY_W),h['tangent_error'],max(0,1-max(unc)/w.mean()),offset,self.phase))
  self.perf.append((j,s,offset,float(avoid),float(ok and not avoid),v.get('depth',0.)if not avoid else 0.))
 def clear_lap(self):
  self.tape=self.tape[-1:]
  self.marks=[];self.obs=[];self.perf=[]
 def update(self,seconds,end):
  if self.pending is None and self.obs and self.perf:
   # 使用刚完成一圈的本车时钟，停下等待的时间也算在内。
   item=finish(self.tape,self.length,len(self.grid),self.tape[0][0],self.tick,self.tape[0][1])
   if item is not None:
    # 保留实际采样的轨迹。比较历史圈速时使用插值过线时刻，消除最后一帧的偏差。
    duration=float(seconds.sum())
    item.update(id='run'+str(self.version+1),command=self.plan['line'].copy(),
                start=end-duration,end=end,seconds=duration)
    self.bank['records'].append(item)
   self.pending=_pool.submit(revise,self.map,self.length,self.obs,self.perf,dict(self.response.info(),usable=measure(self.response)),self.bank,list(self.marks),seconds)
  # 后台忙时也要分圈，避免把两圈的观测和一圈的秒数混用。
  self.clear_lap()
class Pace(Progress):
 def discard(self):
  self.m.clear_lap()
 def revise(self,seconds):
  super().revise(seconds)
  self.m.update(seconds,self.m.tick-float(self.clock.seconds.sum()))
 def before(self):
  super().before()
  if self.m.version>=1:
   # 用行驶到目标速度改变位置所需的时间预先收油。地图定位质量不足时平滑退出。
   m=self.m
   vel=max(0.,m.body_v)
   s=m.phase+np.arange(0.,max(.5,vel*m.response.tau[0]),.4)
   goal=np.interp(s,m.grid,m.plan['pace'],period=m.length)
   trust=float(np.clip(m.audit.get('alpha',0.),0,1))
   self.cap+=trust*min(0.,float(goal.min())/m.response.base[0]-self.cap)
   self.m.response.reference=self.cap
 def after(self,d):
  if super().after(d):self.m.record(d)
