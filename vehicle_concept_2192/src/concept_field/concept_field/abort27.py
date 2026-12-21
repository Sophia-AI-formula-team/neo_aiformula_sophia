"""从候选自身轨迹计算途中改为归零制动后的车身位置。给网络比较，不下发任何动作。"""
import numpy as np

def braking_paths(d):
    # 跟随候选若干控制周期，再按本车制动辨识结果、偏航松弛响应传播。
    # 这些是假设的刹停地点，不改变候选个数或提前规定是否绕行。
    tc=np.array([.30,.85,1.4])[:,None]
    time=d['t'];ext=time[:,-1];size=time.shape[1]-1
    ind=np.minimum(np.maximum(1,np.rint(size*tc/ext[None,:]).astype(int)),size-1)
    j=np.arange(len(time))
    onset=time[j,ind]
    x,y,h=(d[t] for t in ('x','y','h'))
    # 与几何传播一样，回到观测时刻的状态预测。控制器的当前物理参数只取实际可辨识项。
    dt=ext/size
    speed=np.hypot(x[j,ind]-x[j,ind-1],y[j,ind]-y[j,ind-1])/dt
    yaw=(h[j,ind]-h[j,ind-1])/dt
    lower=d['feature'][:,0]*0.+d['braking']
    duration=speed/lower
    aft=np.linspace(0.,1.,11)[None,None,:]*(duration[...,None]+1.5)
    t=onset[...,None]+aft
    travel=np.minimum(aft,duration[...,None])
    dist=speed[...,None]*travel-.5*lower[None,:,None]*travel**2
    steer=h[j,ind][...,None]+.26*yaw[...,None]*(-np.expm1(-aft/.26))
    hd=.5*(steer[:,:,1:]+steer[:,:,:-1])
    x1=np.empty_like(steer);y1=np.empty_like(steer)
    x1[:,:,0]=x[j,ind];y1[:,:,0]=y[j,ind]
    diff=np.diff(dist,axis=2)
    x1[:,:,1:]=x1[:,:,:1]+np.cumsum(diff*np.cos(hd),axis=2)
    y1[:,:,1:]=y1[:,:,:1]+np.cumsum(diff*np.sin(hd),axis=2)
    return x1,y1,steer,t

def footprint(x,y,c,s,ox,oy,radius):
    a=(ox-x)*c+(oy-y)*s
    b=(oy-y)*c-(ox-x)*s
    return np.hypot(np.maximum(0.,np.maximum(-a-.88,a-.28)),np.maximum(0.,abs(b)-.38))-radius

def signal(d,p,seen,m,age):
    from .race27 import forecast
    x,y,h,t=braking_paths(dict(d,braking=float(m.brake)))
    t=t+age
    c=np.cos(h);s=np.sin(h)
    out=np.full((3,)+x.shape[:2],3.)
    edge=np.minimum(y-np.interp(x,p.x,p.right),np.interp(x,p.x,p.left)-y)-.38
    for ob in seen:
        if ob.x<x.min()-ob.radius-.88 or ob.x>x.max()+ob.radius+2.:continue
        ox,oy=forecast(ob,t)
        for i,(a,b)in enumerate(((ox,oy),(ob.x,ob.y),(ob.x+ob.vx*t,ob.y+ob.vy*t))):
            clear=footprint(x,y,c,s,a,b,ob.radius)
            out[i]=np.minimum(out[i],clear.min(axis=2))
    return np.column_stack([out[0].T,out[1].T,out[2].T,edge.min(axis=2).T,x[:,:,-1].T,y[:,:,-1].T])
