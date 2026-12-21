import sys,csv,statistics
for name,num in [('cap30',180),('uncapped',280),('svga',400)]:
 try:rows=[list(map(int,r)) for r in csv.reader(open(name+'.csv')) if len(r)==7 and r[0].isdigit()]
 except OSError:continue
 print(name,len(rows))
 for start,end in [(15,num//2),(num//2+15,num)]:
  v=[r for r in rows if start<=r[0]<end]
  if len(v)<2:continue
  def q(i,j):
   a=sorted((r[i]-r[j])/1e6 for r in v);return [round(a[int(len(a)*x)],3) for x in (.05,.5,.95)]
  print('hz',round((len(v)-1)*1e9/(v[-1][2]-v[0][2]),2),'age at grab',q(2,3),'retrieve',q(5,2),'age at end',q(5,6),'call',q(2,1),'clock',q(4,2),'stamp diff',q(6,3))
