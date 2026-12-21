import sqlite3,glob,struct,os,pickle,cv2,numpy as np,time
from YOLOP_D.concept25 import FastPredictor
from fast import ranges,fmt
net=FastPredictor(device='cpu')
db=sqlite3.connect('file:'+glob.glob('bag/*db3')[0]+'?immutable=1',uri=True)
os.makedirs('cache',exist_ok=True)
T,U=ranges[0]
t=time.time()
for data, in db.execute("select data from messages where topic_id=(select id from topics where name='/concept/view/input/compressed') order by timestamp"):
 s,n=struct.unpack_from('<II',data,4);ns=s*10**9+n
 if not T-1<ns*1e-9<ranges[-1][1]:continue
 file='cache/%d.pkl'%ns
 if os.path.exists(file):continue
 jpg=data[data.index(b'\xff\xd8\xff'):]
 bgr=cv2.imdecode(np.frombuffer(jpg,'uint8'),1)
 im,road,lane,det=net.predict(bgr)
 with open(file+'.tmp','wb')as f:pickle.dump((jpg,np.packbits(road),np.packbits(lane),det),f,protocol=4)
 os.rename(file+'.tmp',file)
 if len(os.listdir('cache'))%100==1:print(fmt(ns),len(os.listdir('cache')),time.time()-t)
