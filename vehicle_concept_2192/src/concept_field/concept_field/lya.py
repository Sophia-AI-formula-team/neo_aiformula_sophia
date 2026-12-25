"""Concept 内的 connected global Omega T。仅保留实装反馈律，完全不依赖 ROS 节点或外部工作区。"""
import math
import numpy as np

SOURCE_SHA256='b4f133d7f57e2b292b005a86133961db373948017c0440895bd9b336d4e42576'

def route_points(curve, yaw, age):
    # 图像上的候选起点已向前推算到控制时刻。将选中轨迹转回当前车身系。
    xy=np.asarray(curve,dtype=float)
    if xy.ndim!=2 or xy.shape[1]!=2 or len(xy)<3 or not np.isfinite(xy).all():
        raise ValueError('missing_curve')
    h=yaw*age
    ca,sa=math.cos(h),math.sin(h)
    rot=np.array([[ca,-sa],[sa,ca]])
    body=(xy-xy[0])@rot
    if body[-1,0]<.65 or np.any(np.diff(body[:,0])<=0):raise ValueError('short_curve')
    # 常规前视点取车辆旧版的 1.5/2.5/3.5 m；短视距等比收近，不在可见路外补点。
    depth=np.array([1.5,2.5,3.5])*min(1.,body[-1,0]/3.5)
    pts=np.column_stack([depth,np.interp(depth,body[:,0],body[:,1])])
    return tuple(tuple(map(float,p)) for p in pts),tuple(tuple(map(float,p)) for p in (pts@rot.T+xy[0]))

def reference(points):
    if (len(points)!=3 or not all(len(pair)==2 for pair in points)
        or not all(math.isfinite(k) for pair in points for k in pair)
        or not 0.<points[0][0]<points[1][0]<points[2][0]):
        raise ValueError('invalid_triplet')
    (Ax,Ay),(Bx,By),(Cx,Cy)=points
    ab=math.atan2(By-Ay,Bx-Ax)
    bc=math.atan2(Cy-By,Cx-Bx)
    return (Ax,Ay,ab),bc,(bc-ab)/.1

class ThreePointLYA:
    def __init__(self,omega_max=.40):
        if not math.isfinite(omega_max) or omega_max<=0:raise ValueError('omega_max')
        self.omega_max=float(omega_max)

    def __call__(self,points,speed,heading=0.,floor=.8,ceiling=4.):
        if not all(map(math.isfinite,[speed,heading,floor,ceiling])) or not 0<floor<=ceiling or speed<=0:
            raise ValueError('invalid_lya_settings')
        (x,y,phi),bc,omega_t=reference(points)
        # 原安装版的纵向项用里程计系 dx。主仓库另一份源码用距离 r，两式不等价。
        dx=x*math.cos(heading)-y*math.sin(heading)
        r=math.hypot(x,y)+.001
        alpha=math.atan2(y,x)
        beta=math.atan2(math.sin(alpha-phi),math.cos(alpha-phi))
        sa,sb=math.sin(alpha),math.sin(beta)
        if abs(sa)<1.e-6:sa=1.e-6
        if abs(sb)<1.e-6:sb=1.e-6
        half=math.sin(2*alpha)/2
        lv,la,k1,k2=.0017,.37,.8,40.
        v=(speed*math.cos(beta)+lv*dx)*math.cos(alpha)
        w=(-.04+la*sa+(k1/sa)*(sa/(k1*r)+sb/(k2*r))*(half*math.cos(beta)-sb)*speed
           -omega_t*sb/k2*(k1/sa)+(k1/sa)*lv*half*(sa/k1+sb/k2))
        if not math.isfinite(v+w):raise ValueError('invalid_lya_output')
        out=(max(floor,min(v,ceiling)),max(-self.omega_max,min(w,self.omega_max)))
        return out,dict(target=(x,y,phi),theta_2=bc,omega_t=omega_t,v_t=speed,odom_heading=heading,
                        before_limit=(v,w),request=out,omega_max=self.omega_max)
