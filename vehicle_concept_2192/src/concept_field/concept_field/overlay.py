"""Same-frame driving view used by the panel, replay figures and compressed recorder."""
import cv2
import numpy as np
from .perception import pixel

FILL=(203,134,31)
LINE=(12,153,255)
GO=(118,240,75)
STOP=(54,65,251)
TEAL=(245,222,76)


def line(im,pts,color,width):
    if len(pts)>=2:
        arr=np.array(pts,np.int32).reshape(-1,1,2)
        cv2.polylines(im,[arr],False,(24,33,43),width+2,cv2.LINE_AA)
        cv2.polylines(im,[arr],False,color,width,cv2.LINE_AA)


def annotate(frame,d,profile):
    im=frame['bgr'].copy()
    tint=cv2.addWeighted(im,.64,np.full_like(im,FILL),.36,0.)
    cv2.copyTo(tint,frame['road'].view(np.uint8),im)
    im[frame['lane']]=LINE
    color=GO if d.speed>0 else STOP
    if d.path is not None:
        p=d.path
        for e,seen in ((p.left,p.left_seen),(p.right,p.right_seen)):
            pts=[]
            for x,y,s in zip(p.x,e,seen):
                if s:
                    pts.append(pixel(x,y))
                else:
                    line(im,pts,TEAL,1)
                    pts=[]
            line(im,pts,TEAL,1)
        line(im,[pixel(x,y) for x,y in zip(p.x,p.axis)],(254,236,234),1)
    if profile=='C' and d.report and d.report.get('paths'):
        # 细线统一绘在透明层上，交叉处不重复加深。
        candidates=im.copy()
        for j,curve in enumerate(d.report['paths']):
            if j!=d.report['choice']:
                pts=np.array([pixel(x,y) for x,y in curve if x>.86],np.int32)
                if len(pts)>1:cv2.polylines(candidates,[pts],False,(255,222,154),1,cv2.LINE_AA)
        cv2.addWeighted(candidates,.52,im,.48,0,im)
        curve=d.report['paths'][d.report['choice']]
        line(im,[pixel(x,y) for x,y in curve if x>.86],GO if d.speed else (90,205,255),3)

    elif d.speed>0.:
        line(im,[pixel(x,.5*d.yaw/d.speed*x*x) for x in np.linspace(.95,2.6,18)],color,3)
    for i,(x,y) in enumerate((d.report or {}).get('image_points',())):
        if x>.3:
            p=pixel(x,y)
            cv2.circle(im,p,6,(20,32,36),-1,cv2.LINE_AA)
            cv2.circle(im,p,4,(249,238,255) if i else TEAL,-1,cv2.LINE_AA)
            if (d.report or {}).get('lya'):
                cv2.putText(im,'ABC'[i],(p[0]+9+i*9,p[1]+6),0,.46,(243,252,252),1,cv2.LINE_AA)
    # 画出网络原框和过滤后的投影位置。切到图像下方的点钳到边框，不能只显示停车文字。
    if profile=='C':
        # 贴地假设通过的原框也给出位置。灰色只表示几何复核，不占用人或桶的警告色。
        for review in (d.report or {}).get('ground_review',()):
            depth,source,score,lat,raw,box,prob=review[:7]
            a,b,x,y=box
            col=(202,203,196)
            cv2.rectangle(im,(a,b),(min(638,x),min(358,y)),col,1,cv2.LINE_AA)
            cv2.putText(im,'floor / '+{1:'person',91:'cone',3:'car'}.get(raw,'obs'),
                (max(1,min(a,543)),max(48,b-3)),0,.36,col,1,cv2.LINE_AA)
        measuring=d.reason=='manual_measurement_only'
        focused=[]
        for o in d.seen:
            block=o in d.blockers
            if o.x<=.10 and not block:continue
            u,v=pixel(max(.15,o.x),o.y)
            pt=(int(np.clip(u,8,631)),int(np.clip(v,54,350)))
            c=STOP if block else ((145,185,255)if o.age else (30,218,251))
            box=getattr(o,'box',())
            if measuring and o.origin in ('occlusion','contour'):
                # Geometry evidence has no detector confidence. Mark position only.
                cv2.circle(im,pt,4,(195,195,195),1,cv2.LINE_AA)
                cv2.putText(im,o.origin.upper(),(max(2,min(535,pt[0]+6)),pt[1]-4),0,.4,(225,225,225),1,cv2.LINE_AA)
                continue
            if box and not o.age:
                a,b,x,y=box
                cv2.rectangle(im,(a,b),(min(x,638),min(y,358)),c,2 if block else 1,cv2.LINE_AA)
            cv2.circle(im,pt,6 if block else 3,c,2,cv2.LINE_AA)
            if block or (o.x<8. and abs(o.y)<3.):focused.append((not block,abs(o.x),pt,c,o))
        for _,_,(x,y),c,o in sorted(focused,key=lambda z:z[:2])[:3]:
            kind=o.kind if measuring else (o.raw_kind or o.kind)
            name={1:'PERSON',91:'CONE',3:'CAR'}.get(kind,'OBS')
            suffix=('MEM %.1fs  HI %.2f'%(o.age,o.peak) if o.age else
                    ('TRK %.3f  HI %.2f'%(o.score,o.peak) if getattr(o,'origin','')=='follow' else
                     ('NEW ' if getattr(o,'origin','')=='new' else '')+'%.3f'%o.score))
            label=('OCCLUSION  %.1fm'%o.x if o.kind==0 else '%s %s  %.1fm'%(name,suffix,o.x))
            size=cv2.getTextSize(label,0,.42,1)[0][0]
            u=int(np.clip(x+9,5,633-size));v=int(np.clip(y-16,67,334))
            cv2.rectangle(im,(u-3,v-14),(u+size+3,v+3),(29,37,40),-1)
            cv2.putText(im,label,(u,v),0,.42,c,1,cv2.LINE_AA)
    else:
        for o in d.seen:
            if o.x>.45:
                pt=pixel(o.x,o.y)
                c=(135,194,255) if o.age else (31,221,255)
                cv2.circle(im,pt,4,c,-1,cv2.LINE_AA)
                if o in d.blockers:cv2.circle(im,pt,9,STOP,2,cv2.LINE_AA)
    # 视频内保留同帧路线编号，驾驶状态和门控原因由窗口单独显示。
    if (d.report or {}).get('paths'):
        cv2.rectangle(im,(8,8),(120,32),(29,37,40),-1)
        cv2.putText(im,'#%02d   %d/%d'%(d.report['selected'],d.report['feasible'],d.report['total']),
                    (15,25),0,.46,(250,249,242),1,cv2.LINE_AA)
    return im
