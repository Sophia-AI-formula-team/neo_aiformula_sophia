from PIL import Image,ImageDraw,ImageFont
import json,math,datetime
from pathlib import Path
root=Path(__file__).parent
a=json.loads((root/'sample.json').read_text())
a=[x for x in a if 4.0146<=x[4][3]<=272.149]
sc=2
img=Image.new('RGB',(1130*sc,725*sc),'#0a1926')
d=ImageDraw.Draw(img)
def font(s):return ImageFont.truetype('/usr/share/fonts/google-noto-sans-mono-cjk-vf-fonts/NotoSansMonoCJK-VF.ttc',s*sc,index=2)
def txt(x,y,t,c='#edf6fc',size=17):
 d.text((x*sc,y*sc),t,fill=c,font=font(size),anchor='lt')
def line(p,c,w):
 if len(p)>1:d.line([(round(x*sc),round(y*sc))for x,y in p],fill=c,width=sc*w,joint='curve')
def dot(p,c,w):
 x,y=p;d.ellipse(((x-w)*sc,(y-w)*sc,(x+w)*sc,(y+w)*sc),fill=c)
def project(row):
 x,y=row[4][:2];return (505-5.9*y,391-5.9*x)
def valid(row):
 v=row[3];z=v.get('adjacent')
 return z and z['age']<=.35 and z['observed_m']>2. and 'fit'in v
def fmt(row):return datetime.datetime.fromtimestamp(row[0]*1e-9).strftime('%H:%M:%S.%f')[:12]
muted='#96b3c5';blue='#51b7ff';green='#55e4bd';orange='#ffbf69';red='#ff8477'
txt(36,24,'Concept   /   第一圈回放',size=27)
txt(36,66,'12 月 21 日    '+fmt(a[0])+' — '+fmt(a[-1])+'    ·    轮速与陀螺积分估计',muted,16)
line([(655,110),(655,664)],'#264154',1)
line([project(r)for r in a],blue,4)
last=None
for r in a:
 if valid(r):
  if last and r[4][3]-last[4][3]<1.25:line([project(last),project(r)],green,9)
  last=r
for tick in range(20,265,40):
 i=next(i for i,r in enumerate(a)if r[4][3]>=tick)
 x,y=project(a[i]);u,v=project(a[i-6]);h=math.atan2(y-v,x-u)
 line([(x+10*math.cos(h+q),y+10*math.sin(h+q))for q in (2.55,)] + [(x,y),(x+10*math.cos(h-2.55),y+10*math.sin(h-2.55))],'#ecf8ff',2)
for r in [a[0],a[-1]]:dot(project(r),orange,7)
txt(455,300,'起点附近',orange,16);line([(522,326),(525,352)],orange,1)
txt(174,305,'约 268 m',size=30);txt(170,349,'首次回到起点附近',muted,16)
txt(156,440,'约 70 m 缺少双车道截面',blue,15);line([(151,450),(126,450)],blue,1)
line([(37,636),(72,636)],blue,4);txt(85,627,'车迹',size=16)
line([(175,636),(210,636)],green,8);txt(224,627,'有双车道观测的路段',size=16)
txt(688,114,'回到起点前后',size=24)
txt(688,160,'13:37:44.692    可用截面，尚差 0.24 m',green,17)
txt(688,202,'13:37:44.759    图像过期，旧版清图',red,17)
txt(688,244,'13:37:44.925    车况不可用，再次中断',red,17)
txt(688,286,'13:37:45.009    可用截面，已越过 0.26 m',green,17)
line([(686,337),(1094,337)],'#264154',1)
txt(688,365,'保留连续里程后的离线结果',size=22)
txt(688,416,'横向偏差       2.15 m   /   允许 3.42 m',size=17)
txt(688,458,'方向偏差       8.38°    /   允许 26.57°',size=17)
txt(688,511,'通过起点截面检查',green,22)
txt(688,552,'离线求解 134 段，只有 52 段有成对观测。',muted,16)
txt(35,683,'颜色标记沿实测车迹绘制，未补画车道边界。起点为离线选取的首个合格截面，距离以该截面为基准。',muted,15)
img.resize((1130,725),Image.Resampling.LANCZOS).save(root/'first-lap.png')
