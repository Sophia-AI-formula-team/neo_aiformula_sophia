from fast import *
print('run',fmt(g[0]['t']),fmt(g[-1]['t']),C(x['geometry_backend']for x in p),C(x['reason'] for x in s),C(x['reason'] for x in g))
print('map',len(l),C(x['stage'] for x in l),l[-1]['distance'],l[-1]['x'],l[-1]['y'],l[-1].get('odom_gaps'),l[-1]['gaps'])
for T,U in ranges+[(ranges[0][0],ranges[-1][1])]:
 active=lambda t:any(t0<=t*1e-9<t1 for t0,t1 in ranges) and T<=t*1e-9<U
 A=[x for x in a if active(x['received_ns'])]
 P=[pt[x['capture_ns']]for x in A if x['capture_ns']in pt]
 D=[x for x in A if x['result']=='accepted']
 O=[x for x in o if active(x['stamp_ns'])]
 Z=[x for x in O if x['zero']]
 print('RUN',fmt(T),fmt(U),round(U-T,2),'dispatch',len(A),C(x['result']for x in A),'positive',sum(x['speed_mps']>0 for x in D),'mode',C((x['settings']['first'],x['settings']['controller'])for x in P))
 print('reasons',C(x['reason']for x in P),'zeros',C(x['why'] for x in Z),'smooth',sum(bool((x['tracking']or{}).get('smooth'))for x in P))
 print('latency',{k:stat([x['dt_ms'][k]for x in P if x['dt_ms'].get(k)!=None])[:3]for k in ('input','inference','codec','planning','request')})
 print('v',stat([abs(x['observed'][0]) for x in P if x['observed']]),'w',stat([abs(x['requested'][1]) for x in P]),'gyro',stat([abs(x['observed'][1]) for x in P if x['observed']]))
 print('wait age',stat([(x['stamp_ns']-next(d['capture_ns'] for d in reversed(a)if d['received_ns']<x['stamp_ns'] and d['result']=='accepted'))*1e-6 for x in Z if x['why']=='waiting_fresh_auto']))
 print('end',C(x['reason'] for x in P if x['issued_ns']>U*1e9-4e9),next(x['reason'] for x in g if x['t']>=U))
print('joy',[(fmt(x['t']),x['reason'],x['joy_fresh'],x['mode']) for x,y in zip(g[1:],g)if x['joy_fresh']!=y['joy_fresh']][-24:])
