"""局部闭环预测产生的候选与整圈参考相接。分组训练，未通过白盒筛选的动作从不参加。"""
import numpy as np
from .time_teacher import features
def input_features(d,fit,width,depth,goal,pace,tau,gv,v,r,last):
 X=features(d,fit,width,depth,goal,pace,tau,gv)
 c,b,k=fit;gap=d['gap'];target=d['target'];t=d['t'];h=d['h']
 departure=np.maximum(0.,-np.diff(d['x'],axis=1)).sum(1)
 side=d['y']-c-d['x']*(b+.5*k*d['x'])
 ridx=np.arange(len(target));a=np.minimum(28,(t<.65).sum(1))
 return np.column_stack([X,abs(d['cmd']-last),abs(d['cmd']),np.maximum(0.,.65-gap),np.maximum(0.,.25-gap)**2,abs(h[ridx,a]-np.arctan(b+k*d['x'][ridx,a])),abs(side[ridx,a]-goal[2]),target-v, np.abs(target-pace[3]),(v*np.abs(k))*target,(target-pace[0]).clip(0),np.maximum(.15-d['edge'],0.),abs(h[:,1]-r*t[:,1])])
def lesson(d,fit,width,depth,goal,pace,tau,gv,v,r,last,ym,yp):
 X=input_features(d,fit,width,depth,goal,pace,tau,gv,v,r,last)
 c,b,k=fit
 # 在共同时间截面放开当前动作，用预测的实际位置、速度、航向回接同一条参考。
 q=np.arange(len(X));dt=d['t'][:,1];T=np.minimum(.95,d['t'][:,-1]*.8)
 j=(T/dt).astype(int);w=T/dt-j
 def obtain(s):return s[q,j]*(1-w)+s[q,j+1]*w
 x,y,h=map(obtain,(d['x'],d['y'],d['h']))
 vel=d['target']+(v-d['target'])*np.exp(-T/tau)
 e=(y-c-x*(b+.5*k*x))/np.hypot(1,b+k*x)-np.interp(x,np.arange(len(goal)),goal)
 heading=h-np.arctan(b+k*x)-np.interp(x,np.arange(len(goal)),np.gradient(goal))
 # 从预计实到位置推到同一前方 15 m 截面，逐米计入回正弧长、曲率限速、制动与重新驱动。
 u=np.linspace(0,1,14);L=15-x;du=L[:,None]/13
 lat=e[:,None]*(1-3*u*u+2*u**3)+(heading*L)[:,None]*u*(1-u)**2
 slope=np.diff(lat,axis=1)/du
 ds=du*np.sqrt(1+slope*slope)
 correction=np.diff(slope,axis=1)/du
 # 不用当前帧二次曲线外推远处路面，只取回接相对教师的多余曲率。
 cost=0*T;vv=vel
 s=x[:,None]+L[:,None]*u
 vp=np.interp(s,np.arange(len(pace)),pace)
 for i in range(13):
  nxt=np.minimum(vp[:,i+1],max(pace)-(max(pace)-vv)*np.exp(-ds[:,i]/(tau*max(pace))))
  cost+=2*ds[:,i]/np.maximum(.2,nxt+vv)
  vv=nxt
 # 已经错过的制动点按超额制动时间计，超出可用回正角速度按缺额累计。
 excess=np.maximum(0,vel-vp[:,0])
 corr=np.abs(correction)*vp[:,1:-1]/np.where(correction>0,yp,ym)
 delay=(np.maximum(corr-1.,0.)*ds[:,1:]/np.maximum(.8,vp[:,1:-1])).sum(1)
 loss=T+cost+excess**2/(2*1.1*vp[:,0].clip(.5))+delay*.12
 # 留足下次重规划时间与横向净距。单位均换算为秒。
 loss+=.1*(np.maximum(0,.50-d['gap'])/.50)**2+.15*(np.maximum(0,.38-d['edge'])/.38)**2
 loss+=.1*np.abs(d['cmd']-last)/3.
 return X,loss
