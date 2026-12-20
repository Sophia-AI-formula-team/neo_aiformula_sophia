"""按几何截面比较整圈耗时。供自建图求解与离线几何参照，两者严格独立。"""
import numpy as np
from scipy.optimize import minimize
from scipy.ndimage import gaussian_filter1d
def optimize(C,N,L,lo,hi,V,rp,rm,tau,ty,brake,seed,hard=False,physical=None):
 n=len(C);ds=L/n; roll=lambda a,i:np.roll(a,i,0)
 # 仅平滑视觉采样的中线，向赛道法向投影还原真实坐标。
 base=C if hard else gaussian_filter1d(C,3.6/ds,axis=0,mode='wrap')
 shift=((base-C)*N).sum(1)
 lo,hi=lo-shift,hi-shift
 def evalpath(x):
  P=base+x[:,None]*N;d=roll(P,-1)-P;h=np.linalg.norm(d,axis=1).clip(.1);t=d/h[:,None]
  a=np.arctan2(t[:,1],t[:,0]);z=a-roll(a,1)
  k=np.arctan2(np.sin(z),np.cos(z))/(.5*(h+roll(h,1)))
  return h,t,k
 if physical is not None:
  from .capacity import evaluate,envelope
  lookup=envelope(physical)
 def pace(x):
  h,t,k=evalpath(x)
  req=k+ty*V*(roll(k,-1)-roll(k,1))/(h+roll(h,1))
  v=np.minimum(V,np.where(req>=0,rp,rm)/np.maximum(abs(req),1e-5))
  if physical is not None:
   v,local=evaluate(h,k,physical,V)
   return dict(time=float(sum(2*h/(v+roll(v,-1)))),length=float(h.sum()),line=x+shift,pace=v,k=k,curve_pace=local)
  # 周期前向驱动、反向刹停限制。
  for _ in range(n):
   a=V-(V-v)*np.exp(-h/(tau*V))
   w=np.minimum(v,np.minimum(roll(a,1),np.sqrt(roll(v,-1)**2+2*brake*h)))
   if np.max(v-w)<1e-7:break
   v=w
  return dict(time=float(sum(2*h/(v+roll(v,-1)))),length=float(h.sum()),line=x+shift,pace=v,k=k)
 def fun(x,sigma):
  h,t,k=evalpath(x)
  l=.5*(h+roll(h,1))
  c=(ty+(physical.get('drift',0.)*V if physical else 0.))*V/(2*ds)
  y=k+c*(roll(k,-1)-roll(k,1))
  fac=np.where(y>0,1/rp,-1/rm)
  z=V*y*fac-1;root=np.hypot(z,sigma)
  norm=(1+(z+root)*.5)/V
  f=l@norm;g=l*.5*(1+z/root)*fac
  if physical is not None:
   # 段均速近似。每个更急的弯会把限速传播回它前面的制动距离。
   v=lookup(y)
   dv=(lookup(y+1.e-5)-lookup(y-1.e-5))/2.e-5
   # 周期路段按等弧长计算，真实变长线段由 pace 再验算。
   hmax=min(n-1,int(np.ceil(V*V/(2*brake*ds))))
   ids=(np.arange(n)[:,None]+np.arange(hmax+1))%n
   reach=np.sqrt(v[ids]**2+2*brake*ds*np.arange(hmax+1))
   weight=np.exp(-(reach-reach.min(1,keepdims=True))/(sigma*V))
   weight/=weight.sum(1,keepdims=True)
   norm=(weight/reach).sum(1)
   # 平滑最大倒数速度的精确梯度。
   delta=-1./reach**2-(1./reach-norm[:,None])/(sigma*V)
   grad=l[:,None]*weight*delta*v[ids]/reach
   g=dv*np.bincount(ids.ravel(),grad.ravel(),minlength=n)
   f=l@norm
  g=g+c*(roll(g,1)-roll(g,-1))
  hl=norm-g*k/l
  a=g/l-roll(g/l,-1)
  v=.5*(hl+roll(hl,-1))[:,None]*t + (a/h)[:,None]*np.column_stack((-t[:,1],t[:,0]))
  return f,np.sum((roll(v,1)-v)*N,1)
 starts=[np.clip(seed-shift,lo,hi),np.clip(-shift,lo,hi)]
 if hard:starts.extend([hi*.88,lo*.4])
 best=pace(starts[0]);base_time=best['time'];stats=[]
 if physical is not None:
  smoother=optimize(C,N,L,lo+shift,hi+shift,V,rp,rm,tau,ty,brake,seed)
  alt=pace(smoother['line']-shift)
  if alt['time']<best['time']:best=alt
  stats.append([-1,0.,0,True,alt['time']])
 for i,x in enumerate(starts):
  for sigma in ([.1,.01,.001] if hard else [.06,.008]):
   sol=minimize(fun,x,args=(sigma,),method='L-BFGS-B',jac=True,bounds=list(zip(lo,hi)),options=dict(maxiter=800 if hard else 240,maxcor=10,ftol=1e-10))
   x=sol.x;res=pace(x);stats.append([i,sigma,sol.nit,bool(sol.success),res['time']])
   if res['time']<best['time']:best=res
 best.update(attempts=stats,seed_time=base_time,used_new=best['time']<base_time,vmax=V,turn_limits=[-rm,rp])
 return best
def on_board(m,profile,cap):
 c,n,q=map(lambda k:np.asarray(m[k],float),('center','normal','quality'))
 limit=np.maximum(0.,np.asarray(m['common'])-m['reserve'])*q
 V=min(profile['usable']['ceiling'],cap*profile['ref_gain'][0],6.*profile['gain'][0])
 _,ty,rm,_,_,_,rp=profile['steering_fit']
 from .swept import bounds
 L=float(m.get('arc_length',np.linalg.norm(np.roll(c,-1,0)-c,axis=1).sum()))
 low,high=bounds(m,L)
 return optimize(c,n,L,low,high,V,max(.01,rp),max(.01,-rm),profile['tau'][0],ty,profile['usable']['brake'],m['line'],physical=profile['usable'])
