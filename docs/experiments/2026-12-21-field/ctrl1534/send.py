from pathlib import Path
import pickle,numpy as np
from replay import plans,state,gates
import json,bisect
files=Path('cases').read_text().splitlines()
out={}
for f in files:
 ns=int(Path(f).stem)
 if ns not in plans:continue
 p=plans[ns];entry=p['issued_ns']-round(p['dt_ms']['planning']*1e6)
 jpg,r,l,det=pickle.loads(Path(f).read_bytes())
 out[ns]=(entry,p['settings'],jpg,r.tobytes(),l.tobytes(),{k:(v.tobytes(),v.dtype.str,v.shape)for k,v in det.items()})
with open('test/frames.bin','wb')as z:pickle.dump((out,state,gates),z,protocol=4)
