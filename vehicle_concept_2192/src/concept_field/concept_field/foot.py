"""行人框底跳动时，用下肢前景与脚下路面交界复核距离。无下肢证据时用原始框。"""
import numpy as np,cv2
from .perception import CY
def support(bgr,l,t,r,b):
    w,h=r-l,b-t
    if h<35 or h<1.42*w or t<4 or b>347 or l<2 or r>638:return b
    y0=max(int(CY),int(t+.53*h));y1=min(359,int(b+.26*h))
    u=int(l);v=int(r)
    if y1-y0<8:return b
    tile=cv2.cvtColor(bgr[y0:y1,u:v],cv2.COLOR_BGR2GRAY)
    floor=float(np.median(tile[-max(2,int(h*.055)):]))
    # 仅使用两脚都在框内的连通证据。行人前景比周围路面暗；光照不符则不订正。
    _,_,boxes,_=cv2.connectedComponentsWithStats((tile<.65*floor).astype('uint8'),8)
    legs=[(i,j,a,d) for i,j,a,d,n in boxes[1:] if j<=.13*h and d>=.19*h and a>=.06*w and a<.89*w and j+d<tile.shape[0]-1 and n>.024*w*h]
    if not legs:return b
    bottom=max(j+d for i,j,a,d in legs)+y0
    if abs(bottom-b)>.22*h:return b
    return float(bottom)
