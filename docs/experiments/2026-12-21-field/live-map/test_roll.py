import link
from types import SimpleNamespace
raw=[0,0,32767,0,0,-32767,0,0,64]
class End(Exception):pass
class Radio:
 def __init__(self):
  self.token=bytes(16);self.n=0;self.now=50.;self.accepted=[];self.drop=True;self.refused=[]
 def bind(self,*a):pass
 def settimeout(self,*a):pass
 def recvfrom(self,*a):
  self.n+=1
  if self.n>6000:raise End()
  self.now+=.01
  return link.pack(b'D',self.token,self.n,0,1,*raw),(link.PC,1)
 def sendto(self,buf,addr):
  kind,token,*_=link.unpack(buf)
  if kind==b'C':
   if self.drop:self.drop=False
   else:self.token=token;self.drop=True
 def tick(self,t):pass
 def accept(self,t,values):
  assert values==raw
  self.accepted.append(t)
  return b'L'
r=Radio();link.socket=SimpleNamespace(socket=lambda *a:r,AF_INET=0,SOCK_DGRAM=0,timeout=TimeoutError)
link.CLOCK=lambda:r.now
try:link.receiver(r)
except End:pass
gap=max(b-a for a,b in zip(r.accepted,r.accepted[1:]))
print(len(r.accepted),gap)
assert gap<.021 and len(r.accepted)>5900
