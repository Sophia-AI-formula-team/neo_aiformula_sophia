"""同一帧先合并重叠框。用局部里程计更新观测，离开近盲区再清除。"""
from dataclasses import dataclass,replace
import numpy as np,math
from . import motion27,crossing27,side27
from .support import Support
from .admission import DEFAULT,compatible,same_footprint,inside
from .foreground import Occlusion
from . import hidden27
from .ground_witness import witness
from .perception import FX,FY,CX,CY,HEIGHT,BODY_R,Obstacle

@dataclass(frozen=True)
class Track(Obstacle):
    vy:float=0.
    hits:int=1
    strong:bool=False
    partial:bool=False
    transverse:float=0.
    vx:float=0.
    trend:float=0.
    trend_time:float=0.
    cone_hits:int=0
    samples:tuple=()
    side_points:tuple=()
    acc:float=0.
    parked:bool=False
    clipped_for:float=0.
    blind_cross:bool=False
    long_obs:tuple=()
    cross:object=None
    box:tuple=()
    support:float=0.
    prior_radius:float=0.
    raw_kind:int=0
    person_age:float=99.
    class_mass:tuple=()
    stability_error:float=1.
    confirm_age:float=0.
    origin:str='new'
    interval:tuple=()
    plane_distance:float=0.

class FloorMotion:
    # 旧的单帧调用者只提供一个过去视点，不能作两视点判定。
    def __init__(self,img,prev,dt,v,w):
        self.match=Support()
        self.match.push(prev,dt,v,w)
        self.match.push(img,dt,v,w)

def detections(det,road,lane,bgr,floor=None,geometry=None,admission=None,follow=False):
    boxes=np.asarray(det['boxes'],float)
    labels=np.asarray(det['labels'])
    scores=np.asarray(det['scores'],float)
    if boxes.shape!=(len(scores),4) or scores.shape!=labels.shape or not np.isfinite(boxes).all() or not np.isfinite(scores).all() or np.any((scores<0)|(scores>1)):raise ValueError('invalid_observation')
    seen=[];review=[];cones=[]
    order=np.argsort(-scores, kind='stable')
    for i in order:
        l,t,r,b=boxes[i];s=float(scores[i]);k=int(labels[i])
        if admission is not None:
            if s<(admission.follow_min if follow else admission.new_track_min):break
            if follow and s>=admission.new_track_min:continue
        if k not in (91,1,3) or s<(.15 if k==91 else .30) or b<=CY+FY*HEIGHT/16:continue
        if not (0<=l<r<=641 and 0<=t<b<=361):raise ValueError('invalid_box')
        if k==91:
            # 同一只强桶内的次级碎片按整桶处理。不要用碎片下沿再生成一个位置。
            if any(ss>s and ((ll<=l and rr>=r and tt<=t and bb>=b) or (ss>=.5 and min(r,rr)-max(l,ll)>.72*(r-l)
                   and min(b,bb)-max(t,tt)>.71*(b-t))) for ll,tt,rr,bb,ss in cones):continue
            cones.append((l,t,r,b,s))
        # 同一视角下被更完整行人框包住的躯干检测不另算一人。
        if k==1 and any(labels[j]==1 and scores[j]>=max(.50,s*.68) and
             boxes[j][3]-boxes[j][1]>1.16*(b-t) and min(boxes[j][2],r)-max(boxes[j][0],l)>.80*(r-l) and
             min(boxes[j][3],b)-max(boxes[j][1],t)>.82*(b-t) for j in order if j!=i):continue
        if k==1 and any(o.kind==1 and min(o.box[2],r)-max(o.box[0],l)>.78*(r-l)
                 and min(o.box[3],b)-max(o.box[1],t)>.82*(b-t) and abs((l+r)-o.box[0]-o.box[2])<.5*(r-l)
                 for o in seen):continue
        if k==1 and bgr is not None:
            from .foot import support as foot
            b=foot(bgr,l,t,r,b)
            # 完整直立人体投影中，深度与像高和脚点均有关，只校正小的相互矛盾。
            if t>8 and b<346 and b-t>1.5*(r-l):
                expected=CY+HEIGHT*(b-t)/1.72
                if abs(b-expected)<.145*(b-t):b=.45*b+.55*expected
        x=FY*HEIGHT/(b-CY)
        if x>7. and s<.42:continue
        if r-l<6 and b-t<13 and s<.40:continue
        a0,b0,c0,d0=map(round,(l,t,r,b))
        if a0>=c0 or b0>=d0:continue
        rect=(a0,b0,c0,d0)
        if geometry is None and floor is not None:geometry=floor.match
        y=(CX-(l+r)*.5)*x/FX
        radius=max({91:.34,1:.30,3:.42}[k],.5*(r-l)*x/FX)
        if b>=355:radius+=.10
        original=float(radius)
        if geometry is not None:
            radius,support=geometry.bound(rect,radius,x,s)
        else:support=0.
        if radius==0.:
            # 保留框和证据供回放。贴地框不能直接清掉旧目标，旧目标还要对自己的投影单独核验。
            review.append((round(x,3),'two_view_plane',round(s,3),round(float(y),3),int(k),rect,support))
            continue
        # 上边缘裁切时也看不见完整的物体。和左右、下缘一样，沿用可见部分和短时运动估计。
        partial=(l<18 or r>622 or t<=9 or b>=351)
        # 距离和方位都相符时只保留一份空间占用。不同方向的独立目标不合并。
        def colocated(o):
            if abs(x-o.x)<.24+.048*x and abs(y-o.y)<.22:return True
            # 不同类别的框也可能由同一个投影产生。只有当二维中心、覆盖区和测距误差均相容时合并。
            ll,tt,rr,bb=o.box
            covered=max(0,min(r,rr)-max(l,ll))*max(0,min(b,bb)-max(t,tt))
            iou=covered/max(1.,(r-l)*(b-t)+(rr-ll)*(bb-tt)-covered)
            # 宽框与窄框的 IoU 可能很小。用交集覆盖较小框多少区分同一位置的类别歧义和相邻实体。
            overlap=covered/max(1.,min((r-l)*(b-t),(rr-ll)*(bb-tt)))
            ray=abs(y*o.x-o.y*x)/max(.1,math.hypot(x,y),math.hypot(o.x,o.y))
            # 截断后的局部框仍有空间下界。重叠框若两个投影中心互落在对方实体内，无法分解为两个不相交实体。
            occupied=covered>0. and math.hypot(x-o.x,y-o.y)<min(radius,o.radius)
            # 脚下的小框、半身框与全身框共享方位时，联合比较框底的测距分辨率和两框重叠。
            # 投影方向不重叠，或可以分解为两个相距足够远的落点时，仍分配两个目标。
            scale=min(o.x,x)
            err=abs(x-o.x)
            pix=abs(b-bb)
            sig=math.hypot(3.,.082*max(b-t,bb-tt))
            close=(err<o.radius+radius or (err<o.radius+radius+.018*scale**2 and pix<2.35*sig))
            return occupied or ((iou>.50 or overlap>.70) and close and ray<min(o.radius,radius))
        match=next((j for j,o in enumerate(seen)if colocated(o)),None)
        if match is not None:
            z=seen[match]
            # 同一物体有多个类别分数，只保留一个物理占用，并单独累计语义证据。
            mass=np.maximum(z.class_mass,[s*(k==c)for c in (1,3,91)])
            # 同一物体的多框都参与后续匹配。只记第一个小框，会让同一物体的第三个框变成静止重影。
            left,top,right,bottom=z.box
            hull=(min(left,a0),min(top,b0),max(right,c0),max(bottom,d0))
            seen[match]=replace(z,box=hull,kind=1 if 1 in (k,z.kind) else z.kind,
                        radius=max(z.radius,radius)+min(.05,.30*abs(y-z.y)),partial=z.partial or partial,
                        prior_radius=max(z.prior_radius,original),support=min(z.support,support),
                        person_age=0. if k==1 else z.person_age,class_mass=tuple(mass))
        else:seen.append(Track(float(x),float(y),float(radius),k,s,peak=s,box=rect,prior_radius=original,
                support=support,raw_kind=k,person_age=0. if k==1 else 99.,class_mass=tuple(s*(k==c)for c in (1,3,91)),strong=s>=.45,partial=partial,cone_hits=int(k==91 and s>=.54)))
    return seen,review

class Objects:
    def __init__(self,admission=DEFAULT):
        self.tracks=[];self.review=[];self.bgr=None;self.geometry=Support()
        self.admission=admission;self.audit={}
        self.occlusion=Occlusion()
        from .silhouette import Hull
        self.hull=Hull()
        from .motion_mix import read_model
        self.motion_model=read_model()
    def update(self,det,road,lane,bgr,dt,v,w):
        self.bgr=bgr
        self.geometry.push(self.bgr,dt,v,w,lane,road)
        limits=self.admission
        new,self.review=detections(det,road,lane,bgr,None,self.geometry,limits)
        c,s=math.cos(w*dt),math.sin(w*dt)
        past=[]
        for o in self.tracks:
            dx=o.x+((min(0.,o.vx) if o.age>0 else o.vx)-v)*dt;dy=o.y-.5*v*w*dt*dt+o.vy*dt
            x=c*dx+s*dy;y=c*dy-s*dx
            cross=o.cross.advance(dt,c,s) if o.cross else None
            if cross and cross.age<3.5:
                step=float(o.cross.offset(dt))
                dx=o.x+o.cross.dx*step-v*dt;dy=o.y+o.cross.dy*step-.5*v*w*dt*dt
                x=c*dx+s*dy;y=c*dy-s*dx
            if x< -BODY_R-max(.38,o.radius):continue
            blind=o.blind_cross or (o.hits>=7 and o.strong and o.transverse>.27 and
                     -.8<o.x<1.95 and abs(o.y)<2.5)
            if o.interval:
                elapsed,ax,ay,vx,vy=o.interval
                blind=blind or (ay*vy<0 and abs(ay+vy*elapsed)<abs(ay) and ax>0)
            if o.age+dt>.75 and not (blind and cross and cross.age<3.5):
                stopped_object=(o.strong and o.hits>=3 and o.transverse<.18 and not o.cross and not o.interval
                                and -BODY_R-o.radius<=x and x<2.+o.radius and abs(y)<o.radius+1.2)
                if not (blind or stopped_object):continue
                # 停在横穿物的盲区内，不能仅因计时到期判定空路。仅沿里程计记住最后占用，
                # 退到车尾后清除。已通过评估、正在驶离的车不反复添加运动速度。
                x=c*(o.x-v*dt)+s*(o.y-.5*v*w*dt*dt)
                y=c*(o.y-.5*v*w*dt*dt)-s*(o.x-v*dt)
                o=replace(o,vx=0.,vy=0.,acc=0.)
                if x< -BODY_R-max(.38,o.radius):continue
            if o.parked and o.kind==91:
                # 部分框只证实物体仍在。移动量只来自本车里程计，不把裁切重复当作运动。
                x=c*(o.x-v*dt)+s*(o.y-.5*v*w*dt*dt)
                y=c*(o.y-.5*v*w*dt*dt)-s*(o.x-v*dt)
            past.append(replace(o,x=x,y=y,person_age=o.person_age+dt,blind_cross=blind,cross=cross,long_obs=motion27.push(o.long_obs,dt,v,w,5.6),samples=motion27.push(o.samples,dt,v,w),side_points=motion27.push(o.side_points,dt,v,w,.56),age=o.age+dt,vy=o.vy*c-o.vx*s,vx=o.vx*c+o.vy*s,confirm_age=o.confirm_age+dt,origin='memory'))
        merged=[]
        from .matching27 import associate
        links,past=associate(new,past)
        from .occupancy_evidence import check_track_start
        new,links=check_track_start(new,links,self.geometry,limits,self.review)
        direct=len(new);tracked=len(links)
        # 先分配强观测。弱观测不参与强框合并，也不能抢占已有匹配或新增占用。
        expands=shadowed=0
        if (past or new) and limits is not None and limits.follow_min<limits.new_track_min:
            low,review=detections(det,road,lane,bgr,None,self.geometry,limits,True)
            self.review.extend(review)
            # 一个弱观测不能既支持当前实体外廓，又让另一个旧目标续命。
            unclaimed=[]
            for other in low:
                hit=next((i for i,o in enumerate(new) if same_footprint(o,other)),None)
                if hit is None:
                    if any(inside(obj,other) for obj in new):shadowed+=1
                    else:unclaimed.append(other)
                elif other.radius>new[hit].radius:
                    new[hit]=replace(new[hit],radius=other.radius)
                    expands+=1
            extra,past=associate(unclaimed,past,lambda a,b:compatible(a,b,limits.new_track_min))
            for i,old in extra.items():
                links[len(new)]=old
                new.append(replace(unclaimed[i],radius=old.radius,strong=False,origin='follow',confirm_age=old.confirm_age))
        self.audit=dict(started=direct-tracked,strong_updates=tracked,weak_updates=len(new)-direct,same_frame_extents=expands,nested_unmatched=shadowed,
                        start_min=limits.new_track_min if limits else None,follow_min=limits.follow_min if limits else None)
        if limits:
            # 和目标列表分开计数，原始候选可在面板审计，但不参与路线打分。
            scores=np.asarray(det['scores'])[np.asarray(det['labels'])==1]
            self.audit.update(person_peak=float(scores.max()) if len(scores) else None,
                person_below_follow=int((scores<limits.follow_min).sum()),
                person_below_start=int((scores<limits.new_track_min).sum()),
                person_inputs=int(len(scores)))
        for row,obs in enumerate(new):
            edge=side27.observe(obs)
            if row in links:
                old=links[row]
                edge=(old.side_points+edge)[-9:]
                if row<direct:obs=replace(obs,origin='update')
                dx=obs.x-old.x
                # 视野边缘切掉一半后，框心会跳向车身，框宽也不再能重新判断半径。
                # 持续多次看到的未截断物体按轮速、陀螺外推，直到重新看全或超时。
                partial=obs.partial and old.strong and old.hits>=3
                # 接近时底边代表底座靠近镜头的一侧，沿视线的框心不再代表中心。
                # 已稳定看见的桶用整段投影定距。越靠近、越被裁切，越信短时里程计。
                known_cone=old.cone_hits>=4 and old.hits>=5 and obs.x<3.6 and abs(dx)<.54
                if known_cone and obs.kind!=1 and obs.radius<.64:
                    alpha=.025 if partial else .24
                else:alpha=(.10 if partial else max(.18,min(.72,2.85/max(.5,obs.x))))
                px=old.x+alpha*dx
                bearing=obs.y/max(.3,obs.x)
                dy=obs.y-old.y-(1.-alpha)*dx*bearing
                vi=old.vy;vx=old.vx;acc=old.acc
                y=old.y+(.06 if partial else .61)*dy
                hist=old.samples
                timeline=old.long_obs
                curve=old.cross if old.cross and old.cross.age<3.5 else None
                if not partial and (obs.strong or old.strong):
                    timeline=(timeline+(motion27.current(obs.x,obs.y),))[-70:]
                    # 是否有可预测的折返取决于历史测量的可辨识程度，不依赖物体标签。
                    if len(timeline)>=23:
                        candidate=crossing27.fit(timeline)
                        if candidate:curve=candidate
                        elif curve and curve.age>.4:curve=None
                    else:curve=None
                    hist=(hist+(motion27.current(obs.x,obs.y),))[-26:]
                    fit=motion27.estimate(hist)
                    if fit is not None:
                        fx,vx,fy,vi,acc=fit
                        px=.52*px+.48*fx;y=.38*y+.62*fy
                # 先把过去位置转入当前车身坐标。静止目标应落在同一位置，
                # 近处一两帧的框底跳动不应推翻更长时间内的方位证据。
                parked=old.parked and partial
                if (not partial and old.kind==91 and old.cone_hits>=5 and len(hist)>=8 and old.transverse<.27
                    and (obs.kind==91 or (old.parked and known_cone and obs.kind==3 and obs.radius<.56))):
                    parked=motion27.stationary(hist)
                clipped=old.clipped_for+old.age if partial else 0.

                if curve:
                    parked=False
                    vi=curve.dy*curve.speed()
                    vx=curve.dx*curve.speed()
                    acc=-curve.freq**2*curve.c*curve.dy
                if parked and old.kind!=1 and obs.kind!=1:
                    if partial:
                        px,y=old.x,old.y
                        obs=replace(obs,stability_error=old.stability_error)
                    else:
                        # 假定静止的中位估计只在测距误差范围内影响融合。
                        centre,error=motion27.stationary_center(hist,obs.radius)
                        obs=replace(obs,stability_error=error)
                        px+=(1.-error)*max(-.18,min(.18,float(centre[0])-px))
                        y+=(1.-error)*max(-.135,min(.135,float(centre[1])-y))
                    vi=vx=acc=0.
                if partial and abs(y)<abs(old.y)-.04:y=old.y
                radius=obs.radius
                if known_cone and obs.kind!=1 and old.kind!=1 and radius<.64 and old.radius<.40:
                    # 在没有新的宽物体证据时，右侧截成半只的已知桶不因错分类自动长成一辆车。
                    radius=old.radius if partial else min(radius,max(.36,.87*old.radius+.13*radius))
                # 截断框不能让唯一轨迹越过真正车辆或行人。保持近处障碍安全占地。
                # 记住时序中的类别竞争，不能把一次错标永久锁成行人。
                # 保留当前独立人框和最近的较大真实占地。类别投票本身不许可穿过目标。
                mass=np.asarray(obs.class_mass)+math.exp(-old.age/.40)*np.asarray(old.class_mass)
                kind=(1,3,91)[int(np.argmax(mass))]
                if obs.kind==1:kind=1
                if min(old.person_age,obs.person_age)<.75 or obs.support>0.:
                    radius=max(radius,old.radius)
                if partial:
                    # 截断使宽度成为下界。用实际可见横向尺寸更新包络，不能把框底重复当成更远的新接地点。
                    a,b,c,d=obs.box
                    measured=(c-a)*max(.0,min(old.x,obs.x))/(2*FX)
                    radius=max(old.radius,measured+.035)
                    if d>=351:px=min(old.x,obs.x)
                    elif edge and edge[-1][0]==0.:
                        # 侧边仍可观测时，旧预测不能压掉重新向车体靠近的测量。
                        # 裁切使底边深度跳变。先用里程计预测深度，检查内侧边有没有向保护范围内移动。
                        inner=abs((a if a>CX else c)-CX)*max(0.,old.x)/FX
                        protected=max(0.,abs(old.y)-old.radius)
                        still=(len(hist)>=7 and abs(vi)<.17 and motion27.stationary(hist))
                        if ((still or (old.kind==91 and obs.kind==91 and old.cone_hits>=5)) and not old.cross
                            and not old.blind_cross and old.x>0. and inner+math.hypot(edge[-1][-1],edge[-1][-2]*inner/old.x)>=protected and old.x>0.):
                            side_y,side_v=y,vi
                        else:
                            side_y,side_v=side27.estimate(edge,y,vi,radius)
                        if abs(side_v-vi)>.01:
                            curve=None
                            acc=0.
                            parked=False
                        y,vi=side_y,side_v
                obs=replace(obs,class_mass=tuple(mass),person_age=min(old.person_age,obs.person_age))
                obs=replace(obs,x=px,y=y,long_obs=timeline,cross=curve,blind_cross=old.blind_cross and partial,parked=parked,clipped_for=clipped,hits=old.hits+1,vy=float(vi),vx=float(vx),kind=kind,samples=hist,acc=acc,
                            transverse=0. if parked else max(math.exp(-old.age/5.0)*old.transverse,abs(float(vi)) if old.hits>=4 else 0.),
                            trend=old.trend if partial or old.age>.3 else math.exp(-old.age/.5)*old.trend+(1.-math.exp(-old.age/.5))*float(vi),
                            trend_time=old.trend_time if partial else min(2.,old.trend_time+old.age),
                            radius=radius,cone_hits=old.cone_hits+obs.cone_hits,peak=max(old.score,old.peak,obs.score),strong=obs.strong or old.strong)
            elif obs.strong and not obs.partial:
                obs=replace(obs,samples=(motion27.current(obs.x,obs.y),),long_obs=(motion27.current(obs.x,obs.y),))
            merged.append(replace(obs,side_points=edge))
        for p in past:
            if p.x>6. and p.age>.32:continue
            dist,confidence,rect=witness(p,self.geometry,merged)
            if confidence and p.plane_distance>0. and dist-p.plane_distance>=.12:
                self.review.append((round(p.x,3),'ground_reobserved',round(p.peak,3),round(p.y,3),p.raw_kind,rect,confidence))
                continue
            p=replace(p,plane_distance=(p.plane_distance or dist) if confidence else 0.)
            # 漏检本身不代表通行。把旧目标随里程计推回当前画面，独立检验它遮住的那一片像素。
            # 实体运动、边缘裁切、盲区、低纹理，或本帧仍有关联实框时均不能据此删除。
            if not (p.partial or p.blind_cross or p.cross or p.x<=0. or not p.box or p.strong):
                l,t,r,b=p.box
                if b>CY and p.x>.1:
                    ratio=FY*HEIGHT/((b-CY)*p.x)
                    u=CX-FX*p.y/p.x;v0=CY+FY*HEIGHT/p.x
                    half=.5*ratio*(r-l)
                    rect=tuple(map(round,[u-half,v0-ratio*(b-t),u+half,v0]))
                    # 纯里程计投影可能落在已经挪开的脚边。必须另有当前相机的地面框支持同一处；
                    # 只有漏检而没有新位置证据时，即使推回去恰好是路面也不删除。
                    corroborated=any(q[1]=='two_view_plane' and math.hypot(q[0]-p.x,q[3]-p.y)<p.radius
                                      for q in self.review)
                    if corroborated and 0<rect[0] and rect[2]<640 and 0<rect[1] and rect[3]<360:
                        _,support=self.geometry.bound(rect,p.radius,p.x,p.peak)
                        if support:
                            self.review.append((round(p.x,3),'projected_plane',round(p.peak,3),round(p.y,3),p.raw_kind,rect,support))
                            continue
            merged.append(p)
        merged=[replace(q,interval=hidden27.estimate(q))for q in merged]
        self.tracks=merged
        patches=self.occlusion.update(bgr,v,w,dt,merged)
        self.audit['occlusions']=len(patches)
        # 只提供给未来轨迹检查。历史仍保存原始拟合，避免学习结果反复用于更新自身。
        hull=self.hull.observe(bgr,det,v,w,dt,merged)
        self.audit['hulls']=len(hull)
        return tuple(self.motion_model.forecast(o) for o in merged)+patches+hull
