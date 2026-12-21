exec(open('diagnose.py').read().split('print(len(p)')[0])
import sqlite3,struct
db=sqlite3.connect(glob.glob('../auto1325/*/*.db3')[0])
def stamps(topic):
 for t,b in db.execute('select timestamp,data from messages join topics on topics.id=topic_id where name=? order by timestamp',(topic,)):
  s,n=struct.unpack_from('<II',b,4);yield s*10**9+n,t
info=dict(stamps('/aiformula_sensing/zed_node/left/camera_info'))
cmd=dict(stamps('/concept/auto_cmd'))
def q(a):
 a=sorted(a);return [round(a[int(len(a)*u)],2) for u in (.05,.5,.95)] if a else None
print('info',len(info),q([(t-n)/1e6 for n,t in info.items()]),'cmd',len(cmd))
pairs=[(v['dt_ms']['input'],(info[v['capture_ns']]-v['capture_ns'])/1e6) for v in p if v['capture_ns'] in info]
print('same stamp',len(pairs),'callback',q([x for x,y in pairs]),'info',q([y for x,y in pairs]),'diff',q([x-y for x,y in pairs]))
auto=[];i=0
for v in p:
 while i+1<len(g) and g[i+1]['t']<=v['issued_ns']/1e9:i+=1
 if g[i]['mode']=='auto':auto.append(v)
for key in ['input','inference','planning','codec','prepare']:
 print(key,[(b,len(vs),sum(v['reason']=='camera_expired' for v in vs),round(100*sum(v['reason']=='camera_expired' for v in vs)/len(vs),1)) for b,vs in [(b,[v for v in auto if (v['dt_ms'][key] > {'input':110,'inference':65,'planning':75,'codec':25,'prepare':20}[key])==b]) for b in (False,True)]])
print('effective',sum(a.get(v['capture_ns'],{}).get('result')=='accepted' and v['requested'][0]>0 for v in auto))
