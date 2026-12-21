import sqlite3,glob,struct,datetime
db=sqlite3.connect('file:'+glob.glob('bag/*db3')[0]+'?immutable=1',uri=True)
def frames():
 for t,b in db.execute("select timestamp,data from messages where topic_id=(select id from topics where name='/aiformula_sensing/vehicle_info') order by timestamp"):
  if len(b)==36 and b[20:24]==b'\x11\x07\0\0' and b[27]==8:
   yield (datetime.datetime.fromtimestamp(t/1e9).strftime('%H:%M:%S.%f'),*struct.unpack_from('<ii',b,28))
rows=list(frames())
print('frames',len(rows))
for i,(t,x,y)in enumerate(rows):
 if max(abs(x),abs(y))>487:print(rows[i-2:i+3])
