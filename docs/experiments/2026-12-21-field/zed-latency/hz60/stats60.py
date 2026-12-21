import csv,os
def pct(a):
 a=sorted(a)
 return [round(a[int(len(a)*q)],2) for q in (.05,.5,.95,.99)]
for hz in ['30','60']:
 f='ros'+hz+'.csv'
 if os.path.exists(f):
  for kind in ('0','1'):
   rows=[list(map(int,r)) for r in csv.reader(open(f)) if r[0]==kind][10:]
   if not rows:continue
   print('ROS',hz,kind,len(rows),'rate',round(1e9*(len(rows)-1)/(rows[-1][-1]-rows[0][-1]),2),'age at pub, DDS, take, end',*[pct((r[y]-r[x])*1e-6 for r in rows) for x,y in [(1,2),(2,3),(3,5),(1,5)]])
 f='d'+hz+'.csv'
 if os.path.exists(f):
  rows=[list(map(float,r)) for r in csv.reader(open(f))][10:]
  if not rows:continue
  print('D19R',hz,len(rows),'rate',round(1e9*(len(rows)-1)/(rows[-1][1]-rows[0][1]),2),'input, rectify, infer, restrict, end',*[pct(r[i] for r in rows) for i in range(2,6)],pct((r[1]-r[0])*1e-6 for r in rows))
