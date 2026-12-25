"""本帧物理测量与旧障碍做一一对应。只有相机量测和运动预测，没有类别到动作的映射。"""
import math
from .perception import CX,FX,CY,FY,HEIGHT

def cost(o,p):
    # 透视越远，框底一个像素换算的距离误差越大。框心方位的角误差小得多。
    dr=o.x-p.x
    dd=o.y-p.y-dr*o.y/max(.3,o.x)
    err=abs(dr)/(.38+.012*o.x**2)+abs(dd)/(.21+.017*o.x)
    if o.partial and p.strong and p.hits>=3 and o.x<2.5:
        err=min(err,abs(dr)/.49+abs(o.y-p.y)/.50)
    if p.x<=0 or not o.box:return err
    l,t,r,b=o.box
    f=(CX-r)*p.x/FX;g=(CX-l)*p.x/FX
    dev=max(0.,f-p.y,p.y-g)
    if o.partial and p.hits>=3:
        if p.x<=o.x+.24 if b>=351 else abs(p.x-o.x)<.61:
            ray=dev/max(.08,p.radius)
            if ray<=1:err=min(err,ray+.30*abs(dr))
    # 用像素域残差处理透视造成的偏差。十米处框底移动三像素，直接换算成米时可能相差两米。
    # 只允许投影相交且尺度连续的观测。一一分配仍由全局匹配完成，不修改近处实测框或车体余量。
    if p.box and not (o.partial or p.partial) and p.age<=.44 and dev==0.:
        ll,tt,rr,bb=p.box
        width=max(1.,r-l);height=max(1.,b-t)
        foot=(b-CY-FY*HEIGHT/p.x)/math.hypot(3.,.075*height)
        axis=((r+l)*.5-CX+FX*p.y/p.x)/math.hypot(2.,.18*width,.40*p.age*FX/p.x)
        size=math.log(height/max(1.,bb-tt)) / (.21+p.age/max(1.,p.x))
        optical=math.sqrt(foot*foot+axis*axis+size*size)
        err=min(err,optical/1.85)
    if p.hits<2 or p.age>.44:return err
    # 同一方位的框底忽高忽低时，比较与旧轨迹预计脚点的像素误差。
    # 观测位置与旧位置均要落在对方投影范围内。单独并行运动的目标保留各自占用。
    projected=CY+FY*HEIGHT/p.x
    err_bottom=abs(b-projected)
    scale=max(.01,min(o.x,p.x))
    delta=abs(o.y/o.x-p.y/p.x)*scale
    if delta<min(p.radius,o.radius) and dev<.45*p.radius and abs(dr)<p.radius+o.radius+.075+.009*scale*scale:
        height=max(1,b-t)
        ref=abs(o.y/o.x-p.y/p.x)*FX
        var=math.hypot(2.5,.092*height)
        sigma=math.hypot(2.,.24*(r-l))
        z=math.hypot(err_bottom/var,ref/sigma)
        err=min(err,z/1.85)
    return err+.18*min(1.,p.age)+.05/(1.+p.hits)

def associate(new,past,allowed_pair=None):
    # 增广路最小代价指派。每个观测自带一个允许新建目标的空配对。
    if not past or not new:return {},past
    limit=1.62
    allowed=[]
    for i,a in enumerate(new):
        row={j:e for j,b in enumerate(past) if (allowed_pair is None or allowed_pair(a,b)) and (e:=cost(a,b))<limit}
        row[len(past)+i]=limit
        allowed.append(row)
    # 稀疏匹配，不构造可能被拥挤画面放大的方阵。候选不相交时一次即结束。
    matches={};owners={}
    for root in range(len(new)):
        # 沿交替路径传播边际代价。已匹配部分具有最小总代价，无负环。
        Q=[root];costs={root:0.};link={};end=(float('inf'),-1,-1)
        for i in Q:
            for j,s in allowed[i].items():
                price=costs[i]+s
                if j not in owners:
                    end=min(end,(price,i,j))
                else:
                    h=owners[j];v=price-allowed[h][j]
                    if h!=i and v<costs.get(h,float('inf'))-1.e-9:
                        link[h]=(i,j);costs[h]=v;Q.append(h)
        _,i,j=end
        while True:
            matches[i]=j;owners[j]=i
            if i==root:break
            i,j=link[i]
    return ({i:past[j] for i,j in matches.items() if j<len(past)},
            [o for j,o in enumerate(past) if j not in owners])
