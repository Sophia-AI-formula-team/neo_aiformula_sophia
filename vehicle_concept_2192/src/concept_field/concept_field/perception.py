"""单帧近场通道。车身坐标 x 向前、y 向左。只把观测到的路面用于停车检查。"""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from concept_yolop.geometry import FX, FY, CX, CY, HEIGHT

# HondaMountProjection 已把原相机变换到这一参考相机。下式不能再乘实际安装高度。
X = np.array([1.02, 1.11, 1.22, 1.35, 1.49, 1.65, 1.82, 2., 2.2, 2.4, 2.65,
              2.9, 3.2, 3.55, 3.95, 4.4, 4.9, 5.45])
STEP = .04
Y = np.arange(-115,116)*STEP
U = np.rint(CX - FX * Y[None,:]/X[:,None]).astype(int)
V = np.rint(CY + FY*HEIGHT/X).astype(int)[:,None]
INSIDE = (U>=0)&(U<640)
PIX = np.clip(U,0,639)
# 闭合小于一条窄标线的间断。不跨越一辆车宽的空白。
PATCH = np.ones((1,5),np.uint8)
MID = len(Y)//2
BODY_W, BODY_F, BODY_R = .38, .28, .88
# 正前方的低分锥桶只在中距复核。两侧另有完整投影检查。
REVIEW_MIN_X = 1.65


def pixel(x,y):
    return (round(CX-FX*y/x), round(CY+FY*HEIGHT/x))


@dataclass
class Corridor:
    x: np.ndarray
    right: np.ndarray
    left: np.ndarray
    right_seen: np.ndarray
    left_seen: np.ndarray
    axis: np.ndarray
    mark_count: int
    width: float
    near_margin: float
    repaired: tuple=()

    def at(self, distance):
        return float(np.interp(distance,self.x,self.axis))

    def points(self, look):
        return [(float(x),self.at(x)) for x in (look,look+.30,look+.60)]


def _mark(edge, idx, direction, line, pixels, supported):
    # 行驶区支持标线两边时视为内部分隔，不把车道内部的线当外缘。
    a,b=max(0,idx-5),min(len(Y),idx+6)
    nearby=np.flatnonzero(line[a:b])+a
    if len(nearby):
        best=int(nearby[np.argmin(abs(nearby-idx))])
        side=best+direction*np.arange(3,9)
        side=side[(side>=0)&(side<len(Y))]
        if len(side) and supported[side].mean()<.34:
            return float(Y[best]),True,True
    # 画幅边缘的截断给出了可见范围，不能当成车道边界来选中心。
    return float(edge),bool(36<=pixels[idx]<=592),False


def _intercept(xx,yy,seen):
    ids=np.flatnonzero(seen & (xx<=2.05))
    if len(ids)<3 or xx[ids[0]]>1.40:
        return None
    x=xx[ids]
    y=yy[ids]
    d=x-x.mean()
    slope=float(np.clip(d.dot(y)/max(d.dot(d),.001),-.75,.75))
    return float(np.median(y-slope*(x-BODY_F)))


def join_surface(pairs,line):
    """合并同一条车道内被路面裂缝切开的两块蓝区。
    两端均须有实测标线，缝内不能有标线，两侧均须有足够路面。
    不从一条孤立路缘猜另一条，也不扩展图像范围。
    """
    if len(pairs)<2:
        return pairs
    for i in range(len(pairs)-1):
        a,b=pairs[i]
        c,d=pairs[i+1]
        if ((c-b)*STEP>.40 or min(b-a,d-c)*STEP<.56 or not 2.5<=(d-a)*STEP<=4.6
                or not Y[a]<0.<Y[d-1] or line[b-1:c+1].any()):
            continue
        if (line[max(0,a-5):a+6].any() and line[d-6:d+5].any()
                and not line[a+6:d-6].any()):
            return [*pairs[:i],(a,d),*pairs[i+2:]]
    return pairs


def _thin_joint(bgr,j,b,c):
    """仅处理深色窄缝。两侧路面须同色，缝内不能有成片亮斑、色块或暗块。"""
    left=PIX[j,c+4]
    right=PIX[j,b-5]
    n=max(3,round(FX*.10/X[j]))
    if left<2 or right>=638 or right-left<2*n+2:
        return False
    v=V[j,0]
    strip=bgr[v-2:v+3,left:right].astype(np.float32)
    edge1=strip[:,:n].mean(axis=(0,1))
    edge2=strip[:,-n:].mean(axis=(0,1))
    ref=(edge1+edge2)*.5
    if np.max(abs(edge1-edge2))>12. or np.ptp(ref)>30. or np.min(ref)<48.:
        return False
    delta=strip-ref
    if np.max(delta)>36. or np.max(np.ptp(delta,axis=2))>34.:
        return False
    dark=delta.mean(axis=2)<-max(23.,ref.mean()*.22)
    # 5 条像素行都须显示一条细缝，且非路面部分横向跨度小于 8 cm。
    if np.min(dark.sum(axis=1))==0:
        return False
    cols=np.flatnonzero((np.abs(delta).max(axis=2)>23.).any(axis=0))
    return bool(len(cols) and cols[0]>=n and cols[-1]<strip.shape[1]-n
                and (cols[-1]-cols[0]+1)*X[j]/FX<=.08)


def bridge_joint(pairs,mask,lines,j,bgr):
    """从可见的近段往前延续。只补路面内部的纵向接缝，不改路缘或障碍。"""
    if len(pairs)<2 or bgr is None or not 1.49<=X[j]<=3.2:
        return pairs,None
    for (a,b),(c,d) in zip(pairs,pairs[1:]):
        if ((c-b)*STEP>.54 or min(b-a,d-c)*STEP<.80 or (d-a)*STEP<2.5 or
            abs(Y[b]+Y[c])>1.5 or lines[j,b-6:c+6].any() or not mask[j-1,b-5:c+5].all()):
            continue
        # 同一画面必须可见夹住该缝的两条相邻标线，且缝两侧都在车道内。
        bound=False
        for row in lines[j:j+9]:
            prev=np.flatnonzero(row[:b])
            following=np.flatnonzero(row[c:])+c
            if len(prev) and len(following):
                r,l=prev[-1],following[0]
                if min(b-r,l-c)*STEP>=.68 and 2.4<=(l-r)*STEP<=4.5 and not row[b:c].any():
                    bound=True
                    break
        if not bound or not _thin_joint(bgr,j,b,c):
            continue
        mask[j,b:c]=1
        diff=np.diff(np.pad(mask[j].astype(np.int8),(1,1)))
        return np.flatnonzero(diff).reshape(-1,2),(float(X[j]),float(Y[b]),float(Y[c]))
    return pairs,None


def corridor(road,lane,prior_width=3.5,bgr=None,short=False):
    if road.shape!=(360,640) or lane.shape!=(360,640):
        raise ValueError('camera_size')
    raw=road[V,PIX] & INSIDE
    lines=lane[V,PIX] & INSIDE
    mask=cv2.morphologyEx(raw.astype(np.uint8),cv2.MORPH_CLOSE,PATCH)
    mask[~INSIDE]=0
    # 只沿与车前相连的区间往远处找，禁止越过断面跳到旁边的沥青。
    changes=np.diff(np.pad(mask,((0,0),(1,1)),mode='constant').astype(np.int8),axis=1)
    rows=[]
    anchor=0.
    holes=0
    marks=0
    repaired=[]
    for j,x in enumerate(X):
        found=np.flatnonzero(changes[j]).reshape(-1,2)
        pairs,repair=bridge_joint(found,mask,lines,j,bgr)
        if repair is not None:
            repaired.append(repair)
        pairs=join_surface(pairs,lines[j])
        best=None
        for a,b in pairs:
            if b-a<16:
                continue
            gap=max(Y[a]-anchor,anchor-Y[b-1],0.)
            if gap>(.05 if j<4 else .12+.06*x):
                continue
            value=gap-.008*min(Y[b-1]-Y[a],3.6)
            if best is None or value<best[0]:
                best=(value,a,b-1)
        if best is None:
            holes+=1
            if j<3 and holes>=2:
                return None,'no_near_road'
            if holes>=2:
                break
            continue
        holes=0
        _,a,b=best
        r,rs,rm=_mark(Y[a],a,-1,lines[j],PIX[j],raw[j])
        l,ls,lm=_mark(Y[b],b,1,lines[j],PIX[j],raw[j])
        # 短半径时向弯心平移搜索起点，限幅避免跳往相邻道路。
        anchor=float(np.clip((r+l)*.5,anchor-.23,anchor+.23))
        rows.append((x,r,l,rs,ls))
        marks+=int(rm)+int(lm)
    # C 允许缩短预览，但仍要求当前图像有连续近场、标线和刹停所需空间。
    count,reach=(7,1.82) if short else (8,2.65)
    if len(rows)<count or rows[-1][0]<reach or rows[0][0]>1.22:
        return None,'road_too_short'
    x,r,l,rs,ls=np.asarray(rows).T
    rs=rs.astype(bool)
    ls=ls.astype(bool)
    # 当前帧、车前左右与路缘外推三项分开检查。
    margin=float(np.min(np.minimum(l[x<=1.35],-r[x<=1.35]))-BODY_W)
    for edge,seen in ((l,ls),(-r,rs)):
        intercept=_intercept(x,edge,seen)
        if intercept is not None:
            margin=min(margin,intercept-BODY_W)
    pair=rs & ls & (l-r>2.2) & (l-r<5.1) & (x<=4.5)
    width=prior_width
    if pair.sum()>=2:
        width=.8*prior_width+.2*float(np.median((l-r)[pair]))
    # 宽度先验只用于选择参考线，不填补检查用的可见空间。
    axis=np.where(rs & ls,(l+r)*.5,np.where(rs,r+width*.5,np.where(ls,l-width*.5,0.)))
    known=rs|ls
    if not known.any() or (marks==0 and int(lines[5:].sum())<4):
        return None,'no_lane_support'
    center=np.interp(x,x[known],axis[known])
    # 对少量破碎轮廓降权。带正则项的二次曲线只拟合本帧短前视范围。
    z=(x-2.)/2
    mat=np.column_stack([np.ones_like(z),z,z*z])
    w=np.where(pair,1.,np.where(known,.54,.06))/(1+z*z)
    base=np.diag([.085,.14,.48])
    for _ in range(2):
        mw=mat.T*w
        coeff=np.linalg.solve(mw@mat+base,mw@center)
        axis=mat@coeff
        w=w/np.maximum(1.,abs(center-axis)/.22)
    result=Corridor(x,r,l,rs,ls,axis,marks,width,margin,tuple(repaired))
    if margin<.015:
        return result,'edge_under_body'
    return result,'ok'


@dataclass(frozen=True)
class Obstacle:
    x: float
    y: float
    radius: float
    kind: int
    score: float
    age: float=0.
    clear_views: int=0
    peak: float=0.


def pavement_seam(road,bgr,u,v,x):
    """只用于已经失去检测的低分中距锥桶。核实地面是否只剩一条窄暗缝。

    不跳过当前检测。要求两侧可见路面、原图连续且只有一条很细的暗纹。
    LED、亮色物体、暗块和接地点落在视野边缘均不作空路证据。
    """
    if bgr is None or not REVIEW_MIN_X<=x<=3.2:
        return False
    scale=FX/x
    inner,outer=round(.32*scale),round(.55*scale)
    half,h=round(.16*scale),round(.27*FY/x)
    if u-outer<4 or u+outer>635 or v-h<4 or v+6>355:
        return False
    regions=[(slice(v-5,v+6),slice(u-outer,u-inner)),(slice(v-5,v+6),slice(u+inner,u+outer))]
    if any(road[a].mean()<.90 for a in regions):
        return False
    l,r=(np.median(bgr[a],axis=(0,1)) for a in regions)
    base=.5*(l+r)
    if np.max(abs(l-r))>12 or np.ptp(base)>30 or np.min(base)<48:
        return False
    area=bgr[v-h:v+3,u-half:u+half+1].astype(np.float32)-base
    if np.max(area)>28 or np.max(np.ptp(area,axis=2))>30:
        return False
    dark=area.mean(axis=2)<-23.
    if not .005<=dark.mean()<=.085:
        return False
    width=dark.shape[1]-np.argmax(dark,axis=1)-np.argmax(dark[:,::-1],axis=1)
    return bool(np.max(width[dark.any(axis=1)])<=max(3,round(.045*scale)))


def transverse_paint(bgr,path):
    """辨认横穿中央视野的窄白带，只决定滚动时能否等待视觉复核。
    即使为真，本帧仍撤销前进，路面、外缘、停车距离都不放宽。
    """
    if (bgr is None or path is None or path.mark_count<4 or path.x[-1]<3.2
            or np.min(path.left[path.x<=1.35])<=0. or np.max(path.right[path.x<=1.35])>=0.):
        return False
    # 9 个采样列须横跨车宽。白带前后均有暗得多的中性路面。
    col=np.rint(CX+np.linspace(-106,106,9)).astype(int)
    patch=bgr[245:359,col,:].astype(float)
    avg=patch.mean(axis=2)
    high=(avg>150)&(np.ptp(patch,axis=2)<28)
    if not high.any(axis=0).all():
        return False
    begin=np.argmax(high,axis=0)
    end=len(high)-np.argmax(high[::-1],axis=0)
    if (np.min(begin)<6 or np.max(end)>len(high)-4 or np.min(end-begin)<6 or np.max(end-begin)>30
            or np.max(abs(np.diff(begin)))>5 or np.max(abs(np.diff(end)))>5):
        return False
    i=np.arange(len(col))
    return bool(np.min(avg[(begin+end)//2,i]-np.maximum(avg[begin-5,i],avg[end+3,i]))>28)


def clear_view(road,bgr,obj,x,y):
    """只认当前确实看见的空路。画幅外、盲区、行人和高分目标不提前清除。
    车辆正前方更严格，要求低分、足够远、路面掩膜和原图均有空路的证据。
    """
    peak=max(obj.score,obj.peak)
    central=abs(y)<=BODY_W+.11+obj.radius
    if road is None or obj.kind==1 or peak>=.45 or x<1.25:
        return False
    if central and (x<REVIEW_MIN_X or bgr is None or obj.kind!=91 or peak>=.25):
        return False
    u,v=pixel(x,y)
    pad=max(4,round(FX*.085/x))
    h=max(6,round(FY*.155/x))
    if u-pad<5 or u+pad>=635 or v-h<5 or v>=352:
        return False
    patch=road[v-h:v,u-pad:u+pad+1]
    if patch.mean()<.88:
        return bool(central and pavement_seam(road,bgr,u,v,x))
    if central:
        # 与两侧同深度路面比较。存在有面积的颜色差、标线或明显纹理时保留障碍。
        if u-pad*3<0 or u+pad*3>=640 or patch.mean()<.95:
            return False
        ref=bgr[v-h:v,u-pad*3:u+pad*3+1]
        refmask=road[v-h:v,u-pad*3:u+pad*3+1]
        if refmask.mean()<.85:
            return False
        pavement=np.median(ref[refmask],axis=0)
        delta=np.abs(bgr[v-h:v,u-pad:u+pad+1].astype(np.float32)-pavement)
        if (delta.max(axis=2)>28).mean()>.10:
            return False
    return True


def obstacles(det):
    boxes=np.asarray(det['boxes'],dtype=float)
    labels=np.asarray(det['labels'])
    scores=np.asarray(det['scores'],dtype=float)
    if (boxes.shape!=(len(scores),4) or labels.shape!=scores.shape or
            not np.isfinite(boxes).all() or not np.isfinite(scores).all() or
            (scores<0).any() or (scores>1).any()):
        raise ValueError('invalid_observation')
    # 用接地点及框宽判断是否会占用行车带。底部被裁切的框按近物处理。
    # 弱小、离地的远处框不承担精确测距。赛道必须预先清空，检测不能替人看守。
    keep=(np.isin(labels,[1,3,91]) & (boxes[:,3]>CY+FY*HEIGHT/7.)
          & (scores>=np.where(labels==91,.15,.30)))
    found=[]
    for (l,t,r,b),kind,score in zip(boxes[keep],labels[keep],scores[keep]):
        if not 0<=l<r<=641 or not 0<=t<b<=361:
            raise ValueError('invalid_box')
        if r-l<6 and b-t<13 and score<.40:
            continue
        x=FY*HEIGHT/(b-CY)
        y=(CX-.5*(l+r))*x/FX
        radius=max({91:.15,1:.28,3:.42}[int(kind)],.5*(r-l)*x/FX)
        if b>=355:
            radius+=.12
        found.append(Obstacle(x,y,radius,int(kind),float(score)))
    return found


def risk(path,v,yaw,obs,speed,age,straight=False,blockers=None):
    # 基于 0.3/0.5 秒的历史收油记录取较低的 1.1 m/s² 作筛查假设。
    # 不是实车制动能力保证。包括当前画面年龄、一个失帧窗口和车头长度。
    moving=max(0.,speed,v)
    stop=BODY_F+.16+moving*(.30+age)+moving*moving/2.2
    reach=max(stop,1.35)
    if not straight and path.x[-1]+.01<reach:
        return 'short_stopping_view',stop
    curvature=yaw/max(.8,v)
    def lateral(d):
        return .5*curvature*np.maximum(0.,d-moving*age)**2
    if not straight:
        where=path.x<=reach+.05
        x=path.x[where]
        disp=lateral(x)
        # 近场同时检查不转向时的过渡路径。预测用自身车速，不用赛道坐标。
        side=BODY_W+.035+BODY_F*np.minimum(.65,abs(curvature)*x)
        if np.any(disp-side<path.right[where]) or np.any(disp+side>path.left[where]):
            return 'path_hits_edge',stop
        if np.any(np.minimum(path.left[where],-path.right[where])[x<=min(1.45,reach)]<BODY_W+.045):
            return 'edge_ahead',stop
    hits=[]
    for o in obs:
        # 静止与刚消失的近场障碍都参与，保留延时和横向误差。
        rad=o.radius+.11+.10*o.age+.22*o.age**2
        if o.x+rad < -BODY_R or o.x-rad>stop+.18:
            continue
        end=float(lateral(min(o.x,stop)))
        if min(0.,end)-BODY_W-rad<=o.y<=max(0.,end)+BODY_W+rad:
            hits.append(o)
    if hits:
        if blockers is not None:
            blockers.extend(hits)
        # 只由实际占据制动通道的物体决定阻断原因，行人优先。
        return {1:'person_ahead',3:'vehicle_ahead',91:'cone_ahead'}[min(o.kind for o in hits)],stop
    return 'ok',stop
