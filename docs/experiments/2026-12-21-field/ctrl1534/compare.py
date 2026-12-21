import json,sys,numpy as np
for name in sys.argv[1:]:
 d=json.load(open(name+'.json'))
 if name==sys.argv[1]:old=d
 assert len(old)==len(d)
 print(name,len(d),'different',sum(x[1:4]!=y[1:4] for x,y in zip(old,d)),'objects',sum(x[5]!=y[5]for x,y in zip(old,d)), 'zero to pos',sum(x[2]==0<y[2]for x,y in zip(old,d)), 'pos to zero',sum(y[2]==0<x[2]for x,y in zip(old,d)), 'changed',sum(bool(y[8])for y in d))
 print('cmd |omega| mean/peak',np.mean([abs(x[3])for x in d]),max(abs(x[3])for x in d), 'TV',sum(abs(x[3]-y[3])for x,y in zip(d,d[1:]) if y[0]-x[0]<3e8),'time',np.percentile([x[4]for x in d],[50,95,99]))
 print('first',[(x[1:4],y[1:4])for x,y in zip(old,d) if x[1:4]!=y[1:4]][:2])
