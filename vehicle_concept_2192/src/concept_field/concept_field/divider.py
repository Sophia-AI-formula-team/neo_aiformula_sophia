"""只处理近处标线与已验证的双车道几何冲突。坐标 y 向左。"""
import numpy as np
from .perception import FX, FY, CX, CY, HEIGHT, BODY_W

def check_paint(image, lane, vr, z, fit, ribbon, now):
    # 无法核对的冲突保持原结论。只有当前三线与上帧搬运过来的分隔线相符时才复查。
    if image is None or ribbon is None:
        return False, 'no_pair'
    cf, right, left, depth, radius, stamp, votes = fit
    bx,by,pr,pl,_,last = ribbon
    if now != stamp or now-last > .31 or votes < 3 or radius >= .31:
        return False, 'weak_layout'
    s = z[:10]
    mid = cf[0] + s*(cf[1] + .5*cf[2]*s)
    if bx[0] > s[0] or bx[-1] < s[-1] or max(abs(pr-right),abs(pl-left)) > .31:
        return False, 'inconsistent_width'
    if np.max(abs(mid-np.interp(s,bx,by))) > radius or np.max(abs(mid)) > BODY_W+.16:
        return False, 'different_line'
    # 用车头附近路面颜色作为同一帧参照。不能用绝对亮度猜白线。
    # 量化与沥青纹理留出小量容差。若冲突位置确有颜色边界、漆或深色结构，则不忽略。
    rows = vr[:10]
    y = (CX-np.arange(lane.shape[1])) * (s[:,None]/FX)
    region = (abs(y)<.95) & (abs(y-mid[:,None])>.20)
    asphalt = image[rows][region].astype(float)
    base = np.median(asphalt,axis=0)
    mad = np.median(abs(asphalt-base),axis=0)
    if max(mad)>8. or min(base)<30 or max(base)>225:
        return False, 'poor_reference'
    # 对冲突像素整片检验，而非只取最亮中心或最窄行。
    j,u = np.nonzero(lane[rows] & (abs(y)<BODY_W+.16) & (abs(y-mid[:,None])>.31))
    err = np.abs(image[rows[j],u].astype(float)-base)
    if not len(j) or np.any(err>np.maximum(12.,4.*mad)):
        return False, 'other_mark'
    # 中央分隔线本身须有可见漆面。无漆、断片太短或线位不符均保留冲突。
    v = np.arange(rows[-1],rows[0]+1,2)
    x = FY*HEIGHT/(v-CY)
    yc = cf[0]+x*(cf[1]+.5*cf[2]*x)
    a,b = np.nonzero(lane[v])
    ok = abs((CX-b)*x[a]/FX-yc[a])<.16
    paint = image[v[a[ok]],b[ok]].astype(float)-base
    bright = (paint>np.maximum(24.,6.*mad)).all(axis=1)
    if np.count_nonzero(np.bincount(a[ok][bright])>=3)<3:
        return False, 'no_visible_paint'
    return True, 'divider_supported'
