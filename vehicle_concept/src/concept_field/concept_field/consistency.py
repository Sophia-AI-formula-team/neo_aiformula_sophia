"""只适用于离线试验。若近处候选在相邻多帧中更符合地面，将证据带回新目标准入。"""
import math
import numpy as np
from .perception import CX,CY,FX,FY,HEIGHT

def motion_evidence(g,box):
    # 至少三个独立历史时刻，所有像素必须在地平线以下；裁切与地平线上方有目标时不适用。
    l,t,r,b=box
    views=g.refs
    if len(views)<3 or g.im is None or t<=CY or l<2 or r>=639 or b>=358:return None
    data=[]
    # 共用同一帧当前影像。相关的观测通过中位数汇总，避免叠加置信。
    try:
        for i in range(0,len(views)-1,2):
            g.refs=views[i:i+2]
            a=g.reference(box)
            if a is None:return None
            data.append(a)
        if len(views)%2:
            g.refs=views[-2:]
            a=g.reference(box)
            if a is None:return None
            data.append(a[-1:])
    finally:g.refs=views
    return np.vstack(data)
def log_ground(box,a):
    if a is None:return 0.
    l,t,r,b=box
    m=min(64.,min(44,r-l)*min(44,b-t)/25.)
    # 每个有效观测的对数似然比。亮度变化与前景中没有被图像运动解释的部分扣回。
    val=a[:,10]/max(.01,m)-2.*a[:,5]-np.maximum(0.,a[:,0]-.55)
    return float(max(0.,np.median(val)))
