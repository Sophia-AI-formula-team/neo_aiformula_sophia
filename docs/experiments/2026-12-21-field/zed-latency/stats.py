import csv,collections,statistics
def q(a):
 a=sorted(a)
 return [round(a[int(len(a)*p)],2) for p in [.05,.5,.95,.99]] if a else []
def load(f,i):return [r[1:] for r in (list(map(int,r)) for r in csv.reader(open(f))) if r[0]==i]
for file in ['times.csv','pairs.csv']:
 for i in (0,1):
  rows=load(file,i)
  if not rows:continue
  print(file,i,len(rows),round(1e9*(len(rows)-1)/(rows[-1][-1]-rows[0][-1]),2))
  print('stamp/pub,wire,rx/end,total',*[q((r[y]-r[x])/1e6 for r in rows) for x,y in [(0,1),(1,2),(2,4),(0,4)]])
  if not i:
   print('capture intervals',collections.Counter(round((r[0]-p[0])/1e6) for p,r in zip(rows,rows[1:])).most_common(6))
   print('pub period',q((r[1]-p[1])/1e6 for p,r in zip(rows,rows[1:])))
   print('prepub bins ms',sorted(collections.Counter(round((r[1]-r[0])/5e6)*5 for r in rows).items())[:16])
   source={r[0]:r[1] for r in rows}
for i in (0,1):
 rows=load('callbacks.csv',i)
 if not rows:continue
 print('py',i,len(rows),round(1e9*(len(rows)-1)/(rows[-1][-1]-rows[0][-1]),2),'total',q((t-n)/1e6 for n,t in rows),'matched',sum(n in source for n,t in rows),'afterpub',q((t-source[n])/1e6 for n,t in rows if n in source))
