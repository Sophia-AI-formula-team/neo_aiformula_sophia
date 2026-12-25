"""车身坐标连续性只用来给当帧安全的提议重新评分，不对最终电机指令做低通。"""
import numpy as np
def consistent(self,d,seen,v,r,dt,model,scores):
 prior=getattr(self,'last_path',None)
 self.last_path=None
 if seen or d['short'] or dt>.2 or v<1.:
  return scores,None
 self.keep_current=True
 if prior is None or len(scores)<2:return scores,None
 # 用上一次轮速、陀螺和本帧测量将旧轨迹放到当前车身系。只保留实际重叠的前方部分。
 px,py,pv,pr=prior
 yaw=.5*(r+pr)*dt;arc=.5*(v+pv)*dt
 ca=np.cos(yaw);sa=np.sin(yaw)
 x=(px-arc)*ca+(py-.5*yaw*arc)*sa
 y=-(px-arc)*sa+(py-.5*yaw*arc)*ca
 if np.any(np.diff(x)<=0):return scores,None
 # 看一个转向和驱动响应距离。换线和入弯所需的远端差异仍由选路网络决定。
 end=min(float(x[-1]),float(d['x'][:,-1].min()),v*(model.tau[0]+3*model.table.tau))
 if end<=1:return scores,None
 ahead=np.linspace(.5*end,end,6)
 old=np.interp(ahead,x,y)
 pred=np.array([np.interp(ahead,xx,yy)for xx,yy in zip(d['x'],d['y'])])
 # 使用整个合格集合的横移离散度和评分离散度归一化。横向需求差异超过当帧可分辨范围才惩罚。
 err=np.sqrt(np.mean((pred-old)**2,axis=1))
 width=max(.04,float(np.sqrt(np.mean(np.var(pred,axis=0)))))
 penalty=np.std(scores)*(1-np.exp(-.5*(err/width)**2))
 final=scores-penalty
 return final,dict(previous_best=int(np.argmax(scores)),gap=float(err[np.argmax(scores)]),picked=float(err[np.argmax(final)]),length=end)
