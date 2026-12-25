"""离线预研。旋转补偿后，使用多条地面纹理带的独立相关峰确认纵向位移。"""
import cv2,math,numpy as np
f=254.391622;cx=330.01302;cy=181.14964;H=.655
pitch=.012
u=np.arange(224)*pitch+1.10
v=(np.arange(224)-112)*pitch
X,Y=np.meshgrid(u,v,indexing='ij')
def view(im,heading):
 c,s=math.cos(heading),math.sin(heading)
 x=X*c-Y*s;y=X*s+Y*c
 g=cv2.remap(im,(cx-f*y/x).astype('f'),(cy+f*H/x).astype('f'),cv2.INTER_LINEAR)
 a=g.astype('f')
 return (a-cv2.blur(a,(13,13)))/np.maximum(4.,cv2.blur(abs(a-cv2.blur(a,(13,13))),(13,13)))
def rate(old,im,heading):
 ref=view(old,0.)
 patch=view(im,-heading)
 shifts=[]
 for i in (12,80,148):
    score=cv2.matchTemplate(ref[3:212,i-11:i+64+11],patch[13:157,i:i+64],cv2.TM_CCOEFF_NORMED)
    _,quality,_,(col,row)=cv2.minMaxLoc(score)
    if quality<.20 or row<=0 or row>=len(score)-1:continue
    a,b,c=score[row-1:row+2,col]
    dv=.5*(a-c)/(a+c-2*b+1e-6)
    side=np.nan
    if 0<col<score.shape[1]-1:
        a,b,c=score[row,col-1:col+2]
        side=(col-11+.5*(a-c)/(a+c-2*b+1e-6))*pitch/.10
    shifts.append((float((row-10+dv)*pitch/.10),float(quality),float(side)))
 if len(shifts)<2:return np.nan
 est,weights,lateral=np.array(shifts).T
 best=np.abs(est-est[:,None])<.38
 cluster=best[np.argmax(best@weights)]
 if cluster.sum()<2:return np.nan
 x=np.average(est[cluster],weights=weights[cluster])
 # 取同一批纹理匹配的横向位移，换到两帧中点的车身朝向。
 y=np.average(lateral[cluster],weights=weights[cluster])-x*heading*.5
 return x,y
