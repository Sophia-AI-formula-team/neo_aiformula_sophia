"""Same Jetson and perception pipeline. Report the median and tail for each profile."""
import csv
from pathlib import Path
root=Path(__file__).resolve().parent
def read(file):
 with open(file) as f:return [list(map(int,r[:2]))+list(map(float,r[2:])) for r in csv.reader(f)]
def pct(a,q):
 return sorted(a)[int(len(a)*q)]
def pair(a):
 return '%.1f / %.1f'%(pct(a,.50),pct(a,.95))
def hz(stamps):
 return 1e9*(len(stamps)-1)/(stamps[-1]-stamps[0])
print('| SDK / ROS | 左图接收 Hz | ROS 取图 ms | D19R 入口 ms | 推理 ms | 识别完成 ms | 识别 Hz | 相邻结果间隔 ms |')
print('|---|---:|---:|---:|---:|---:|---:|---:|')
for k,label in [('30','30 / 30 原配置'),('60','60 / 60'),('6030','60 / 30 隔帧发布')]:
 folder=root if k=='6030' else root.parent/'hz60'
 if not (folder/f'd{k}.csv').exists(): continue
 ros=[r for r in read(folder/f'ros{k}.csv') if r[0]==0][10:]
 d=read(folder/f'd{k}.csv')[10:]
 print('| %s | %.2f | %s | %s | %s | %s | %.2f | %s |'%(label,hz([r[-1] for r in ros]),pair([(r[-1]-r[1])/1e6 for r in ros]),pair([r[2] for r in d]),pair([r[4] for r in d]),pair([(r[1]-r[0])/1e6 for r in d]),hz([r[1] for r in d]),pair([(b[1]-a[1])/1e6 for a,b in zip(d,d[1:])])))
