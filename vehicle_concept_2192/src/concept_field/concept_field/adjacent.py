"""用同一张图的成组标线拟合两条相邻通道。历史点在当前车身系，禁止读取场次或地图。"""
import math
import numpy as np
from .perception import Corridor,FX,CX,BODY_W

def triples(height,lane,z,vr,width):
    # 远端投影在弯中拉长。用三条近似同向、间距相符的线估计局部切线及法向宽度。
    j,u=np.nonzero(np.diff(np.pad(lane[vr].astype(np.int8),((0,0),(1,1))),axis=1))
    if len(j)<6:return None
    end=u[1::2];begin=u[::2];row=j[::2]
    span=(end-begin)*z[row]/FX
    take=(span<.58+.02*z[row])&(z[row]>=2.)&(z[row]<10.6)
    if take.sum()<9:return None
    row=row[take];pos=(CX-.5*(begin[take]+end[take]-1))*z[row]/FX
    at=np.flatnonzero(row[:-2]==row[2:])+1
    if len(at)<3:return None
    lo=pos[at+1];m=pos[at];hi=pos[at-1]
    a=m-lo;b=hi-m;x=z[row[at]]
    valid=(np.minimum(a,b)>2.64)&(np.maximum(a,b)<5.85)&(abs(a-b)<1.2+.025*x)&(abs(m)<2.+.84*x)
    if not valid.any():return None
    # 一条截面只投一票。多个同样成立的三线组合属于交叉口，不能以它拓宽道路。
    ys=row[at][valid];ids,cnt=np.unique(ys,return_counts=True)
    one=np.isin(ys,ids[cnt==1])
    return np.stack([x[valid],lo[valid],m[valid],hi[valid]],1)[one]

def fit_group(x,y,weights):
    mid=np.average(x,weights=weights)
    d=x-mid
    a=np.stack((np.ones_like(x),d,.5*d*d),1)
    w=weights
    for _ in range(3):
        aw=a.T*w
        coef=np.linalg.solve(aw@a+np.diag((1.e-7,.20,5.)),aw@y)
        residue=abs(a@coef-y)
        w=weights/np.maximum(1.,residue/.20)
    return np.array([coef[0]-coef[1]*mid+.5*coef[2]*mid*mid,coef[1]-coef[2]*mid,coef[2]]),residue

def register(lane,vr,z,coef,w,confidence):
    # 利用同一截面的真实边线和分隔线更新。虚线空挡时，左右外缘同时可见也能确定分隔线。
    edge=np.diff(np.pad(lane[vr].astype(np.int8),((0,0),(1,1))),axis=1)
    j,p=np.nonzero(edge)
    rows=j[::2];x=z[rows]
    if len(rows)<5:return None
    y=(CX-(p[::2]+p[1::2]-1)*.5)*x/FX
    line=(x<10.6)&((p[1::2]-p[::2])*x/FX<.60+.02*x)
    x=x[line];y=y[line];rows=rows[line]
    d=y-coef[0]-coef[1]*x-.5*coef[2]*x*x
    stretch=np.sqrt(1.+np.square(coef[1]+coef[2]*x))
    residual=abs(d[:,None]-stretch[:,None]*w[None,:])
    label=residual.argmin(1)
    good=residual[np.arange(len(x)),label]<confidence[label]+.024*x
    # 同一截面、同一边界有多个可能位置时，视作未知。
    Y=np.full((len(z),3),np.nan)
    idx=3*rows[good]+label[good]
    uniq,index,n=np.unique(idx,return_index=True,return_counts=True)
    Y.ravel()[uniq[n==1]]=y[good][index[n==1]]
    counts=np.isfinite(Y)
    direct=counts[:,1]
    outer=counts[:,0]&counts[:,2]
    match=(counts.sum(1)>=2)
    longitudinal=(direct.sum()>=4 and np.ptp(z[direct])>=1.) or (outer.sum()>=4 and np.ptp(z[outer])>=1.)
    if not longitudinal or match.sum()<3:return None
    # 以实测中线优先，仅在缺口用两侧外缘按历史法向宽度比例内插。
    m=np.where(direct,Y[:,1],Y[:,0]+(Y[:,2]-Y[:,0])*(-w[0])/(w[2]-w[0]))
    supported=np.isfinite(m)
    return z[supported],m[supported],np.where(match[supported],1.,.5),counts.sum(0)

def observed_outer(road,lane,vr,X,midline,scale,width,side,projected):
    # 近处看到的外缘比从远处分隔线沿法向平移一个车道更准。只用纵向连贯且
    # 内侧有路面支持的线段进行校正。车道间断、无三线支持时不创造新路面。
    N=len(X)
    index,edges=np.nonzero(np.diff(np.pad(lane[vr[:N]].astype(np.int8),((0,0),(1,1))),axis=1))
    rows=index[::2];l=edges[::2];r=edges[1::2]
    u=(l+r-1)*.5
    y=(CX-u)*X[rows]/FX
    w=(y-midline[rows])*side/scale[rows]
    physical=(r-l)*X[rows]/FX
    use=(abs(w-width)<.24*width)&(physical<.58+.02*X[rows])
    # 同侧同时多线可见时，保留更靠内的线，绝不越过它去选择别的边界。
    coordinates=np.full(N,np.inf)
    np.minimum.at(coordinates,rows[use],side*y[use])
    exists=np.isfinite(coordinates)
    if exists.sum()<4:return projected,None
    x=X[exists];q=coordinates[exists]
    # 量测残差超过投影和量化不确定度的点不能用来增加可走空间。
    coef,resid=fit_group(x,q,np.ones_like(x))
    good=resid<.10+.018*x
    if good.sum()<4 or np.ptp(x[good])<1.2:return projected,None
    yout=side*projected
    measured=np.flatnonzero(exists)[good]
    line=q[good]
    # 路面分割只在本车一侧成立。蓝区不支持的外缘只能限缩。
    x1=X[measured]
    pixels=CX-FX*side*(line[:,None]-np.array([.20,.35,.50]))/x1[:,None]
    inside=(pixels>=0)&(pixels<639)
    supported=(road[vr[measured,None],np.clip(np.rint(pixels).astype(int),0,639)].astype(bool)&inside).sum(1)>=2
    errors=.035+np.minimum(.15,resid[good])+.004*x1
    updated=np.where(supported,line-errors,np.minimum(yout[measured],line-errors))
    yout[measured]=updated
    # 对齐原路面的车头外推口径。只有近场也稳定见到整段边界才使用。
    local=(x1<2.7)&supported
    near=None
    if local.sum()>=5 and x1[local].min()<1.4:
        near=float(coef[0]+.28*coef[1]+.5*.28**2*coef[2]-BODY_W-np.median(errors[local]))
    return side*yout,near

class Adjacent:
    def __init__(self):
        self.last=None
        self.points=np.empty((0,5))
        self.ref=None
        self.mass=0.
        self.ribbon=None
    def update(self,now,v,r,marks):
        dt=now-self.last if self.last is not None else 0.
        self.last=now
        if not 0.<dt<.31:self.points=np.empty((0,5));self.ref=None;self.ribbon=None
        rot=r*dt;c=math.cos(rot);s=math.sin(rot)
        if self.ribbon is not None:
            bx,by,*tail=self.ribbon
            xx=bx-v*dt;yy=by-.5*v*r*dt*dt
            self.ribbon=(c*xx+s*yy,c*yy-s*xx,*tail)
        if len(self.points):
            age,x,lo,m,hi=self.points.T
            dx=x-v*dt;dy=m-.5*v*r*dt*dt
            y=c*dy-s*dx
            # 运动时旋转到当前车身系，左右宽度作为同一截面的度量随中线搬运。
            self.points=np.stack([age+dt,c*dx+s*dy,y+(lo-m),y,y+(hi-m)],1)
            self.points=self.points[(age+dt<=1.2)&(self.points[:,1]>.25)]
        if marks is None or len(marks)<3:return
        self.points=np.vstack([self.points,np.column_stack([np.zeros(len(marks)),marks])])
    def fuse(self,p,why,stats,now,v,r,z,vr,lane,road,width,bgr=None):
        tr=triples(len(z),lane,z,vr,width)
        self.update(now,v,r,tr)
        # DA 只标本车道。在跨虚线时，先用里程计搬运的外缘和本帧纵线验证是否确实存在第二条通道。
        # 没有历史路宽、当前图像缺少道路、或路肩侵入车体时，不依赖过去的处置放行。
        if why not in ('ok','edge_under_body','no_lane_support','road_too_short','narrow_passage','no_near_road'):return p,why
        fit=None
        if len(self.points)>=13:
            age,x,lo,mid,hi=self.points.T
            if np.min(x)<=6.4 and np.ptp(x)>3.05:
                cf,res=fit_group(x,mid,np.exp(-age/.58)/(1.+(x/7.)**2))
                support=res<.19+.018*x
                valid=support&(age==0.)
                if (support.sum()>=10 and valid.sum()>=3 and valid.sum()>=.63*(age==0.).sum()
                     and np.ptp(x[support])>2.5 and abs(cf[1])<.76 and abs(cf[2])<.16):
                    slope=np.sqrt(1.+np.square(cf[1]+cf[2]*x))
                    u=((mid-lo)/slope)[support];w=((hi-mid)/slope)[support]
                    R=float(np.median(u));L=float(np.median(w))
                    drift=float(max(np.median(abs(u-R)),np.median(abs(w-L))))
                    if min(R,L)>2.65 and max(R,L)<5.38 and drift<.34:
                        fit=(cf,R,L,float(x[support].max()),.12+float(np.median(res[support]))+drift,
                             now,int(valid.sum()))
        history=None
        if fit is None and self.ribbon is not None:
            bx,by,R,L,radius,stamp=self.ribbon
            if bx[-1]>2.45 and np.ptp(bx)>1.55:
                cf,_=fit_group(bx,by,np.ones_like(bx))
                history=register(lane,vr,z,cf,np.array([-R,0.,L]),np.array([.31,.16,.31]))
                if history is not None:
                    hx,hy,wt,n=history
                    cf,res=fit_group(np.r_[bx,hx],np.r_[by,hy],np.r_[np.full(len(bx),.38),wt])
                    if abs(cf[1])<.8 and abs(cf[2])<.17 and np.median(res[-len(hx):])<.18:
                        # 成对的新观测是真正的新增长度。仅用老截面会每步缩掉一截网格。
                        paired=hx[wt==1.]
                        extend=len(paired)>=4 and np.ptp(paired)>1.3
                        depth=float(paired.max()) if extend else float(min(bx[-1],hx.max()+.35))
                        # 仅持续观察到两侧时才能刷新全部宽度的时效。
                        if extend and min(n[0],n[2])>=4:stamp=now
                        fit=(cf,R,L,depth,radius,stamp,len(hx))
        if fit is None:return p,why
        cf,R,L,depth,radius,stamp,votes=fit
        if depth<2.6:return p,why
        recent=now-stamp
        if history is None:
            measured=register(lane,vr,z,cf,np.array([-R,0.,L]),np.array([.34,.30,.34]))
            if measured is not None:
                hx,hy,wt,_=measured
                joint,rr=fit_group(np.r_[x[support],hx],np.r_[mid[support],hy],
                                      np.r_[np.exp(-age[support]/.38),2.*wt])
                if abs(joint[1])<.8 and abs(joint[2])<.17 and np.median(rr[-len(hx):])<.16:
                    cf=joint
        if np.count_nonzero(road[vr[:8]].mean(axis=1)>.25)<4:return p,why
        # 独立检查车身旁的真实标线。若发现与分隔线不相容的近侧外缘，保留单通道结论。
        if why in ('edge_under_body','narrow_passage','no_near_road'):
            j,i=np.nonzero(lane[vr[:10]])
            lateral=(CX-i)*z[j]/FX
            expected=cf[0]+cf[1]*z[j]+.5*cf[2]*z[j]*z[j]
            conflict=(abs(lateral)<BODY_W+.16)&(abs(lateral-expected)>.31)
            if np.unique(j[conflict]).size>=3:
                from .divider import check_paint
                consistent, evidence = check_paint(bgr,lane,vr,z,(cf,*fit[1:]),self.ribbon,now)
                stats['divider_check']=dict(evidence=evidence,rows=int(np.unique(j[conflict]).size))
                if not consistent:return p,why
        memx=z[z<=depth+.001]
        self.ribbon=(memx,cf[0]+cf[1]*memx+.5*cf[2]*memx*memx,R,L,radius,stamp)
        R,L=min(R,width*1.12),min(L,width*1.12)
        # 两侧最后可见的时间分开累计。视野一侧被裁切时，另一侧的连续观测不会过期。
        # 保留通道只到其不确定度耗尽路宽为止，不会在某一帧突然切到另一条外缘。
        if history is None:
            self.seen_edges=np.full(2,now)
        else:
            observed=np.array([n[0],n[2]])>=4
            self.seen_edges=np.where(observed,now,self.seen_edges)
        age_side=np.maximum(0.,now-self.seen_edges)
        shrink=.12*age_side+.04*age_side**2
        right=max(0.,R-radius-shrink[0])
        left=max(0.,L-radius-shrink[1])
        X=z[z<=depth+.001]
        midline=cf[0]+cf[1]*X+.5*cf[2]*X*X
        scale=np.sqrt(1+np.square(cf[1]+cf[2]*X))
        span=len(X)
        lower=midline-right*scale
        upper=midline+left*scale
        # 局部道路中心不突然换道。用车体和分界线的实测关系初始化，随后优先延续相对位置。
        a=cf[0]+cf[1]*.28+.5*cf[2]*.28**2
        if abs(a)>max(L,R)-BODY_W:return p,why
        near_min=min(a+left,-a+right)-BODY_W
        lower,nr=observed_outer(road,lane,vr,X,midline,scale,R,-1.,lower)
        upper,nl=observed_outer(road,lane,vr,X,midline,scale,L,1.,upper)
        near_min=min(nr if nr is not None else right-a-BODY_W,nl if nl is not None else left+a-BODY_W)
        if near_min<=.015:return p,why
        sgn=-1. if a>=0. else 1.
        if self.ref is not None and abs(a)<.5*min(R,L):sgn=self.ref
        w0=R if sgn<0 else L
        axis=midline+.5*sgn*w0*scale
        # 将同一对路缘与本车原始通道交叉校验。分界线彼侧多出的观测只在同一组标线成立时有效。
        if p is not None and why=='ok':
            compare=np.interp(X,p.x,p.axis)
            delta=np.median(abs(axis-compare)[X<4.8])
            if delta>.75 and abs(a)>.9 and np.median(abs(abs(compare-midline)-.5*w0*scale)[X<4.8])>.72:return p,why
            if delta<.75:
                axis=compare
                if p.x[-1]>X[-1]:
                    more=p.x>X[-1]
                    lower=np.r_[lower,p.right[more]]
                    upper=np.r_[upper,p.left[more]]
                    axis=np.r_[axis,p.axis[more]]
                    X=np.r_[X,p.x[more]]
        # 近车处有任意可见的近侧实际外缘越入车体时，不以多通道结果覆盖。
        if why in ('edge_under_body','narrow_passage','no_near_road') and abs(a)>1.38:return p,why
        self.ref=sgn
        seen=np.ones(len(X),bool)
        out=Corridor(X,lower,upper,seen,seen,axis,int(3*votes),float(w0),float(near_min))
        out.adjacent=True
        out.paired_rows=span
        stats.update(adjacent=dict(width=[R,L],at_zero=float(a),rows=votes,radius=float(radius),
            observed_m=depth,original=why,age=recent,edge_age=age_side.tolist()),fit=cf.tolist(),margin=float(near_min),width=float(w0),depth=float(X[-1]))
        return out,'ok'
