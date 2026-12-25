"""从当前和上一帧的俯视投影估计成像平移量，修正同一物体在过去视角中的位置。
只作用于图像配准。运动预测、实际净距、停止条件始终使用原始轮速和陀螺测量。
"""
import numpy as np
import math,cv2
from .perception import FX,FY,CX,CY,HEIGHT

N=192
RESOLUTION=.021
def maps():
    rows,cols=np.mgrid[:N,:N]
    d=1.+rows*RESOLUTION
    y=(cols-N*.5)*RESOLUTION
    u=CX+FX*y/d;v=CY+FY*HEIGHT/d
    return cv2.convertMaps(u.astype('f'),v.astype('f'),cv2.CV_16SC2)
U,V=maps()
WINDOW=cv2.createHanningWindow((N,N),cv2.CV_32F)
class Registration:
    def __init__(self):
        self.prev=None
        self.measurement=None
    def estimate(self,im,boxes,prior,heading):
        self.measurement=None
        if im is None:
            self.prev=None
            return prior
        bird=cv2.remap(cv2.cvtColor(im,cv2.COLOR_BGR2GRAY),U,V,cv2.INTER_LINEAR)
        patch=bird.astype('f')-cv2.blur(bird,(11,11))
        prev=self.prev;self.prev=patch
        if prev is None or prior<=0:return prior
        (lateral,advance),response=cv2.phaseCorrelate(patch.copy(),prev.copy(),WINDOW)
        if not all(math.isfinite(v)for v in (lateral,advance,response)):return prior
        dx=advance*RESOLUTION
        # 纹理不足、横向视差大、图像运动方向与车轮矛盾时，让历史图像自动退回轮速预测。
        # 相邻两帧的相位相关会在
        # 没有纹理的区域给出接近零的峰值。独立像素量化误差不能积成一次“刹停”。
        # 小于图像分辨力的相关峰经常是纹理少时的原点伪峰。以平移量相对像素
        # 分辨力的连续信息量降权，同时避免放大轮速与影像已经一致时的量化噪声。
        signal=dx*dx/(dx*dx+(2*RESOLUTION)**2)
        quality=max(0.,response)*signal if dx>0. else 0.
        scatter=(1.+(lateral*RESOLUTION/.07)**2+(heading/.06)**2)
        confidence=quality**4/(quality**4+.115**4*scatter)
        weight=confidence*(dx-prior)**2/((dx-prior)**2+(.5*RESOLUTION)**2)
        self.measurement=(float(prior),float(dx),float(response),float(weight))
        return prior+weight*(dx-prior)
