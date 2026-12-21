from fast import *
T,U=ranges[0]
P=[x for x in p if T<x['issued_ns']/1e9<U]
print('gyro',stat([abs(x['observed'][1]) for x in P if x['observed']]))
for i in range(0,len(P),55):
 z=P[i:i+55];w=[x['requested'][1]for x in z];vv=[x['observed'][1]for x in z if x['observed']];print(fmt(z[0]['issued_ns']),' '.join(str(round(x,2))for x in [min(w),max(w),min(vv),max(vv)]),'sign',sum(x*y<0 for x,y in zip(w,w[1:])),'stop',sum(not x['requested'][0]for x in z),'obj',sum(bool(x['objects']) for x in z),'slow',sum(x['dt_ms']['planning']>80 for x in z))
for d in P:
 if d['requested'][1]<-1.5:
  i=P.index(d);break
for d in P[i-4:i+9]:
 x=d['tracking'] or {};r=x.get('observed_road')or {};print(fmt(d['issued_ns']),d['reason'],[round(x,2)for x in d['requested']],round((d['observed'] or [0,0])[1],2),str(r.get('fit'))[:34],str(d['objects'])[:45],d['dt_ms']['planning'])
print('latencies by objects')
for n in range(6):
 rows=[x for x in P if len(x['objects'])==n]
 print(n,len(rows),stat([x['dt_ms']['planning']for x in rows]))
