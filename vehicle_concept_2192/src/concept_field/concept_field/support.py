"""将同一观测在过去视点重投影，估计扫掠所需的空间范围。无颜色、纹理模板或地点表。"""
from .perception import FX,FY,CX,CY,HEIGHT
import numpy as np
import math,cv2
from .ground_alignment import Registration
from . import fast27

# 图像到同一水平面上齐次坐标。z 为假设的离地高度。
def projection(z):
    return np.array([[0.,0.,1.],[-1./FX,0.,CX/FX],[0.,1./(FY*(HEIGHT-z)),-CY/(FY*(HEIGHT-z))]])
HYPOTHESES=(0.,.12,.24,.40)
PLANES=tuple((np.linalg.inv(projection(z)),projection(z)) for z in HYPOTHESES)

SAMPLE=np.array([[0.,0.],[1.,0.],[-1.,0.],[0.,1.],[0.,-1.]],'f')[:,None,:]
CAMERA=np.array([FX,FY,CX,CY,HEIGHT,*HYPOTHESES],dtype=np.float64)
class Support:
    def __init__(self):
        self.history=[]
        self.views=Registration()
        self.refs=[]
        self.im=None;self.lane=None

    def push(self,img,dt,v,r,lane=None,road=None,boxes=()):
        self.motion=None
        self.refs=[];self.im=img;self.lane=lane
        if img is None or dt<=0 or dt>.25 or v<=0:
            self.history=[]
            self.views=Registration()
            return
        a=r*dt;c=math.cos(a);s=math.sin(a)
        travel=self.views.estimate(img,boxes,v*dt,a)
        self.motion=self.views.measurement
        dx=travel if abs(a)<1.e-5 else travel*s/a
        dy=.5*travel*a if abs(a)<1.e-5 else travel*(1-c)/a
        step=np.array([[c,-s,dx],[s,c,dy],[0.,0.,1.]])
        self.history=[(dist+travel,elapsed+dt,m@step,old)for dist,elapsed,m,old in self.history if elapsed+dt<=.65]
        for dist,t,m,old in self.history:
            # 视差足够的两个不同视点，只有旧图，没有等待下一帧。
            if dist>=.12 and (not self.refs or dist-self.refs[-1][0]>=.13):
                self.refs.append((dist,m,old))
                if len(self.refs)==5:break
        if not self.history or self.history[0][0]>=.044:
            self.history=[(0.,0.,np.eye(3),(img,lane)),*self.history[:15]]

    @staticmethod
    def alignment(rgb,paint):
        # 只用配准后的亮度对标线分割作方差分析。亮暗方向未知，也不依赖某种颜色。
        if paint is None or not np.any(paint):return 0.
        y=cv2.cvtColor(rgb,cv2.COLOR_BGR2GRAY)
        p=paint.astype('f',copy=False)
        q=y-y.mean();g=p-p.mean()
        return float(np.sum(q*g)**2/((np.sum(q*q)+y.size*8.**2)*(np.sum(g*g)+1.e-4)))
    def independent(self,rect):
        # 同时取框外的一圈像素，物体自己不能修正相机运动。
        l,t,r,b=rect
        step=max(2,int(math.ceil(max(r-l,b-t)/18.)))
        pad=max(14,min(38,max(b-t,r-l)))
        a=np.arange(max(1,l-pad),min(639,r+pad),step)
        e=np.arange(max(int(CY)+1,t-pad),min(359,b+pad),step)
        u,v=np.meshgrid(a,e)
        use=(u<l-3)|(u>=r+3)|(v<t-3)|(v>=b+3)
        u=u[use];v=v[use]
        return PLANES[0][1]@np.stack([u,v,np.ones_like(u)]),self.im[v,u].mean(axis=1).astype('f')

    def register(self,ref,m,halo):
        # 用框外道路的纹理，估计视点之间里程计的局部投影残差。
        # 将相同的小修正同时施加到候选平面和立体模型，对所有目标一视同仁。
        X,im=halo
        uv=PLANES[0][0]@m@X
        a=(uv[:2]/np.maximum(1.e-6,uv[2:])).T.astype('f')
        ok=(a[:,0]>2)&(a[:,0]<637)&(a[:,1]>2)&(a[:,1]<357)
        if ok.sum()<20:return np.zeros(2)
        coords=a[ok];y=im[ok]
        offset=np.zeros(2,'f')
        for i in range(2):
            xx=coords[None]+offset+SAMPLE
            val=cv2.remap(ref,xx,None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE).mean(axis=2)
            grad=np.stack([val[1]-val[2],val[3]-val[4]])*.5
            err=y-val[0]
            # Cauchy 权重让非路面像素不会主导估计。没有梯度信息的方向靠姿态先验。
            w=1./(1.+np.square(err/28.))
            A=grad*w
            obs=A@grad.T
            p=14.**2/.8**2
            inc=np.linalg.solve(obs+np.eye(2)*p,A@err-p*offset)
            offset+=inc/max(1.,np.linalg.norm(inc))
        return offset
    def residuals(self,rect,base=None):
        if not fast27.NATIVE:return self.reference(rect,base)
        if len(self.refs)<2:return None
        a,b,c,d=rect
        if not (0<=a<c<=640 and 0<=b<d<=360) or d<=CY or (c-a)*(d-b)<32:return None
        depth=FY*HEIGHT/((d if base is None else base)-CY)
        width=min(c-a,44)
        target=depth*.38*min(1.,width/24.)
        first=min(range(len(self.refs)-1),key=lambda i:abs(self.refs[i][0]-target))
        second=min(range(first+1,len(self.refs)),key=lambda i:abs(self.refs[i][0]-target*2.))
        x,m,(p,mark)=self.refs[first]
        y,n,(q,paint)=self.refs[second]
        sources=(self.im,self.lane,p,mark,q,paint)
        for i,image in enumerate(sources):
            if image is None and i%2:continue
            if image is None or not image.flags.c_contiguous:return self.reference(rect,base)
            if i%2:
                if image.dtype!=bool or image.shape!=(360,640):return self.reference(rect,base)
            elif image.dtype!=np.uint8 or image.shape!=(360,640,3):return self.reference(rect,base)
        matrix=np.empty((2,10),dtype=np.float64)
        matrix[0,:9]=m.reshape(9);matrix[1,:9]=n.reshape(9);matrix[:,9]=(x,y)
        bound=np.array([a,b,c,d,d if base is None else base],dtype=np.int32)
        out=np.empty((2,11),dtype=np.float64)
        buffers=(bound,CAMERA,*sources,matrix,out)
        status=fast27.NATIVE.plane27(*(v.ctypes.data if v is not None else None for v in buffers))
        if status<0 or (status and not np.isfinite(out).all()):return self.reference(rect,base)
        return out if status else None
    def reference(self,rect,base=None):
        if len(self.refs)<2:return None
        a,b,c,d=rect
        if not(0<=a<c<=640 and 0<=b<d<=360):return None
        # 除多种离地高度外，用直立表面竞争解释同一组像素。上方看不见地面的射线只计入遮挡。
        if (c-a)*(d-b)<32:return None
        w=min(c-a,44);h=min(d-b,44)
        u,v=np.meshgrid(np.linspace(a,c-1,w),np.linspace(b,d-1,h))
        grid=np.stack([u.ravel(),v.ravel(),np.ones(u.size)])
        current=self.im[np.rint(v).astype(int),np.rint(u).astype(int)].astype('f')
        # 目标内部几乎没有纹理时，平面与直立两种解释不可区分。不能靠周围背景的视差消掉目标。
        texture=float(np.mean(np.var(current,axis=(0,1))))
        if texture<=1.e-6:return None
        tests=[]
        labels=self.lane[np.rint(v).astype(int),np.rint(u).astype(int)] if self.lane is not None else None
        current_corr=self.alignment(current,labels)
        # 深/宽目标选择能提供足够视差的基线。窄目标隔得太远时像素量化占主导。
        if d<=CY:return None
        depth=FY*HEIGHT/((d if base is None else base)-CY)
        facade=np.stack([np.full(u.size,depth),(CX-u.ravel())*depth/FX,np.ones(u.size)])
        stride=depth*.38*min(1.,w/24.)
        first=int(np.argmin([abs(q[0]-stride)for q in self.refs[:-1]]))
        second=first+1+int(np.argmin([abs(q[0]-2*stride)for q in self.refs[first+1:]]))
        halo=self.independent(rect)
        for travel,m,(prev,mark) in [self.refs[first],self.refs[second]]:
            coords=np.stack([inv@m@plane@grid for inv,plane in PLANES])
            xy=coords[:,:2]/np.maximum(1.e-6,coords[:,2:])
            z,y,_=m@facade
            face=np.stack([CX-FX*y/z,CY+(v.ravel()-CY)*depth/z])
            xy=np.concatenate([xy,face[None]],axis=0)
            xy+=self.register(prev,m,halo)[None,:,None]
            # 弯道透视会令少量边缘采样落到前一帧之外。无重叠区没有证据，不允许用复制的黑边作匹配。
            valid=(v>CY)&((xy[0,0]>=1)&(xy[0,0]<=638)&(xy[0,1]>=1)&(xy[0,1]<=358)).reshape(h,w)
            if valid.mean()<.75:return None
            uv=xy.transpose(0,2,1).reshape(len(xy)*h,w,2).astype('f')
            old=cv2.remap(prev,uv,None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE).reshape(-1,h,w,3).astype('f')
            # 给所有高度相同的光度噪声尺度。只在具有视差分辨力的采样点上作比较。
            res=np.max(np.abs(old-current[None]),axis=3)
            contrast=np.max(np.abs(old[1:]-old[:1]),axis=3).mean(axis=0)
            weight=valid*contrast/(contrast+14.)*texture/(texture+14.**2)
            e=((np.log1p((res/14.)**2)*weight[None]).sum(axis=(1,2)))/(1.e-6+weight.sum())
            line=0.
            if current_corr and mark is not None:
                # 同一片区域在旧图也须有独立的标线证据。人体遮住线时，即便上次确实有线，此项也不独立放行。
                ref=cv2.remap(mark.view(np.uint8),uv[:h],None,cv2.INTER_NEAREST)
                past=self.alignment(old[0],ref)
                den=float(np.sum(ref)+np.sum(labels))
                agree=2.*float(np.sum(ref*labels))/max(den,1.)
                line=math.sqrt(max(0.,current_corr*past))*agree
            # 框底往往压到另一种纹理。在中部像素比较整块纹理的透视变化，拟合亮度与偏置。
            # 任何竞争平面或立面都可以解释时不加证据。平坦的无纹理块也不会单凭低残差获益。
            inside=valid&(u>a+.08*(c-a))&(u<a+.92*(c-a))&(v>b+.08*(d-b))&(v<b+.80*(d-b))
            score=0.
            if np.any(inside):
                probe=current[inside].astype('d').mean(1);proxy=old[:,inside].astype('d').mean(2)
                xx=probe-probe.mean();yy=proxy-proxy.mean(1,keepdims=True)
                s1=xx@xx;s2=(yy*yy).sum(1);n0=len(xx)
                r2=np.maximum(0.,yy@xx)**2/((s1+.10*n0)*(s2+.10*n0))
                # 在线性亮度变换下比较残差方差。空间相关的 5×5 像素只计一份证据。
                # 当前地面若解释不了一半方差，则没有足够证据排除一个未知物体。
                other=max(.5,float(np.max(r2[1:])))
                score=.5*min(64.,n0/25.)*math.log((1.-other)/(1.-r2[0]))
            # 低分辨率下细纹理有采样误差。对五个空间假设使用相同低通核，联合评估整框。
            # 同一图的两种尺度取证据较好的一种，不相加；局部立体反证仍然有效。
            pooled=-100.
            if valid.all() and h>=5 and w>=5:
                views=np.concatenate([current[None],old]).astype('d').mean(axis=3)
                vlow=cv2.GaussianBlur(views.transpose(1,2,0),(5,5),0).reshape(-1,6)
                vlow-=vlow.mean(axis=0)
                gram=vlow[:,0]@vlow
                vss=(vlow*vlow).sum(axis=0)+w*h
                r2=np.maximum(0.,gram[1:])**2/(vss[0]*vss[1:])
                pooled=.5*min(64.,w*h/25.)*math.log((1.-max(.5,float(r2[1:].max())))/(1.-float(r2[0])))
            tests.append([*e[:4],float(weight.mean()),float(((res[0]>40)&valid).mean()+.5*(1.-valid.mean())),float(travel),float(e[4]),line,score,pooled])
        return np.asarray(tests)

    def bound(self,rect,radius,distance,score,base=None,cap=None):
        # 同时检验两段历史。无支持或照度/视差不足时保持整个先验包络。
        e=self.residuals(rect,base)
        if e is None:return radius,0.
        # 两个旧视点分别给出抬离地面与贴地的图像误差比。相关像素按 3×3 为一份证据。
        # 候选框的检测得分只影响先验，不直接选择任何驾驶动作。
        area=(rect[2]-rect[0])*(rect[3]-rect[1])
        n=np.minimum(64.,area*e[:,4]/9.)
        elevated=np.minimum(e[:,1:4].min(1),e[:,7])
        fit=np.log((elevated+.03)/(e[:,0]+.03))
        # 无法解释的前景和亮度突变会抵消地面证据。
        # 对两类非路面解释做边缘化。直立面和水平面先验各一半，后者再平均分给各高度。
        # 只有所有竞争解释在两个过去视角都劣于地面才接受证据。
        ratios=np.log((e[:,[1,2,3,7]]+.03)/(e[:,:1]+.03))
        odds=np.exp(-n[:,None]*np.minimum(1.5,ratios))
        avg=.5*odds[:,3]+.5*odds[:,:3].mean(1)
        evidence=-np.log(np.maximum(1.e-90,avg))/np.maximum(1.e-6,n)-3.*e[:,5]-np.maximum(0.,e[:,0]-.55)
        # 两次观测都不能偏向离地假设。两段图像由同一当前画面得到，平均而非当成独立证据相加。
        log_ratio=float(np.mean(n*evidence)) if np.min(fit)>0. else 0.
        # 标线头是同一次识别的另一份观测。比较“单一表面”和“标线/非标线”对局部亮度的解释，
        # 用有效样本数做模型复杂度扣减。旧视点的外观与平面不能明显相悖，不确定时仍保留目标。
        if np.min(e[:,8])>0.:
            m=min(64.,area/25.)
            ll=-.5*m*np.log(np.maximum(.001,1.-e[:,8]))-.5*math.log(m)
            # 掩膜重叠已经同时包含两帧间的位移不匹配。分割证据与光度误差不再重复相扣。
            # 与平面解释矛盾的直立视差仍抵消该证据。
            score_line=ll+np.minimum(0.,elevated-e[:,0])*np.sqrt(n)
            log_ratio=max(log_ratio,float(np.min(score_line)))
        if e.shape[1]>9:
            # 两视点均有纹理对应，未配准的前景区域仍扣除证据。与亮度差规则不重复加分。
            evidence=float(np.min(e[:,9]-n*(3.*e[:,5]+np.maximum(0.,e[:,0]-.55))))
            log_ratio=max(log_ratio,evidence)
        if e.shape[1]>10 and (e[:,10]>0.).all() and np.min(fit)>0.:
            m=min(64.,min(44,rect[2]-rect[0])*min(44,rect[3]-rect[1])/25.)
            # 两个历史视角共用当前图，按相关系数 1/2 折减。任一视角有立体反证均回退。
            joint=(2./3.)*float(np.sum(e[:,10]-m*(2.*e[:,5]+np.maximum(0.,e[:,0]-.55))))
            log_ratio=max(log_ratio,joint)
        prior=math.log(max(.001,score)/max(.001,1.-score))
        if cap is not None:log_ratio=min(cap+prior,log_ratio)
        if log_ratio-prior>math.log(199.):
            return 0.,float(1./(1+math.exp(max(-120.,prior-log_ratio))))
        # 对分辨率只够区分“贴地与竖立”、还区分不了两个相近平面高度的观测，
        # 将边缘量化不确定度交给较大的区域再检验。外围贡献由框内最弱的竖立面反证约束。
        # 两个视点均需提供支持。内框本身更像某个抬高平面时，不能用周围路面覆盖。
        if base is None and np.min(n*fit)>-1.:
            vertical=n*(ratios[:,3]-3.*e[:,5]-np.maximum(0.,e[:,0]-.55))
            ceiling=2.*float(np.min(vertical-prior))
            a,b,c,d=rect
            if ceiling>math.log(199.) and min(a,b,640-c,360-d)>=3:
                return self.bound((a-3,b-3,c+3,d+3),radius,distance,score,d,ceiling)
        # 证据不足时保留完整先验，包括低分和截断目标。
        return radius,0.
