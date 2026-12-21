"""从最近的实际画面检验短小且底边不可见的新框。无证据时照常保留。"""
import cv2,numpy as np
from .support import PLANES
from .perception import FX,FY,CY
def ground(o,g):
    if not o.box or not o.partial or g.im is None or len(g.refs)<3:return None
    l,t,r,b=o.box
    if b<351 or t<=CY or l<=18 or r>=622:return None
    # 顶部、左右都在图内。下沿被截时按最近地面距离给可见宽度和高度取上界。
    size=max((r-l)*o.x/FX,(b-t)*o.x/FY)
    if size>=.5*o.prior_radius or min(b-t,r-l)<4:return None
    y,x=np.mgrid[t:b,l:r].astype('f')
    cur=g.im[t:b,l:r]
    if np.mean(cur.std((0,1)))<14:return None
    # 以框外特征配准。插值误差最多允许一个低分辨率像素，不优化框内变形。
    halo=g.independent(o.box);L,H=PLANES[0]
    tests=[]
    for distance,M,(old,_) in g.refs[:3]:
        w=L@M@H@np.vstack((x.ravel(),y.ravel(),np.ones(x.size)))
        uv=w[:2]/w[2]+g.register(old,M,halo)[:,None]
        if np.min(uv)<2 or max(uv[0])>637 or max(uv[1])>357:return None
        sample=uv.T.reshape(x.shape+(2,)).astype('f')
        pred=cv2.remap(old,sample,None,cv2.INTER_LINEAR)
        a=pred.astype(float).ravel();b0=cur.astype(float).ravel()
        corr=float(np.dot(a-a.mean(),b0-b0.mean())/max(1.,np.std(a)*np.std(b0)*len(a)))
        tests.append([corr,float(np.mean(abs(a-b0)))])
    return size,tests
