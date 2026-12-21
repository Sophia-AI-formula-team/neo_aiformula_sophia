from fast import *
import sqlite3,glob,struct
db=sqlite3.connect('file:'+glob.glob('bag/*db3')[0]+'?immutable=1',uri=True)
for topic in ('/aiformula_control/joy_node/joy','/aiformula_control/joy_node/joy_l2_throttle', '/concept/auto_cmd'):
 rows=[(t,sec*10**9+nsec,b[16:16+int.from_bytes(b[12:16],"little")-1]) for t,b in db.execute("select timestamp,data from messages where topic_id=(select id from topics where name=?) order by timestamp",(topic,)) for sec,nsec in [struct.unpack_from('<II',b,4)]]
 print(topic,len(rows),C(x[2] for x in rows).most_common(3))
 for x,y in zip(rows,rows[1:]):
  if y[0]-x[0]>200e6:print(fmt(x[0]),fmt(y[0]),round((y[0]-x[0])/1e6),round((y[1]-x[1])/1e6))
Z=[(x['stamp_ns'],y['stamp_ns']) for x,y in zip(o,o[1:]) if x['why']=='waiting_fresh_auto' and x['zero']]
print('wait',len(Z),fmt(Z[0][0]),fmt(Z[-1][0]),sum(t1-t for t,t1 in Z)/1e9,stat([(t1-t)/1e6 for t,t1 in Z]))
nxt=[next(d for d in a if d['received_ns']>t and d['result']=='accepted')for t,_ in Z]
prev=[next(d for d in reversed(a) if d['received_ns']<=t and d['result']=='accepted')for t,_ in Z]
print('next',C(pt[d['capture_ns']]['reason'] for d in nxt),C(len(pt[d['capture_ns']]['objects']) for d in nxt))
print('prev',C(pt[d['capture_ns']]['reason'] for d in prev))
print('prev to next interval',stat([(y['received_ns']-x['received_ns'])/1e6 for x,y in zip(prev,nxt)]))
for ds in (prev,nxt):
 print({k:stat([pt[d['capture_ns']]['dt_ms'][k]for d in ds]) for k in ('input','inference','codec','planning','request')})
print('map',len(l[-1]['trail']),l[-1]['sections'][:1])
