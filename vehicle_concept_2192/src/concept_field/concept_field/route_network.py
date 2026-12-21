"""每个候选读取自身轨迹与所有可行轨迹的汇总。只接受硬约束已筛过的集合。"""
import numpy as np
import json
from pathlib import Path
from .path_value import Value
from .trajectory_features import values

class Routes:
    def __init__(self,file=None):
        self.inputs=Value()
        data=json.loads(Path(file or Path(__file__).with_name('route_network.json')).read_bytes())
        self.version=data['version'];self.digest=data['fit']
        self.params={k:np.asarray(v,float)for k,v in data['params'].items()}
        sizes={'mean':(152,),'std':(152,),'encode.weight':(48,152),'encode.bias':(48,),
               'per.weight':(32,48),'per.bias':(32,),'context.weight':(32,48),
               'head.weight':(3,32),'head.bias':(3,),'skip.weight':(3,152)}
        if set(sizes)!=set(self.params) or any(x.shape!=sizes[k]or not np.isfinite(x).all()for k,x in self.params.items()) or np.min(self.params['std'])<=0:
            raise ValueError('trajectory model dimensions')
    def output(self,features):
        p=self.params;z=np.clip((features-p['mean'])/p['std'],-5.,5.)
        enc=np.maximum(z@p['encode.weight'].T+p['encode.bias'],0.)
        c=enc.mean(0)@p['context.weight'].T
        decision=np.maximum(enc@p['per.weight'].T+c+p['per.bias'],0.)
        return decision@p['head.weight'].T+p['head.bias']+z@p['skip.weight'].T
    def rank(self,prior,d,p,seen,model,age):
        raw,feats=values(prior,d,p,seen,model,age,self.inputs)
        if feats is None:
            a=self.inputs.outputs(raw)
            return a[:,0],dict(network=self.inputs.version,interaction=False)
        y=self.output(feats)
        return y[:,0],dict(network=self.version,interaction=True,
            forecast_gap=y[:,2].round(4).tolist(),risk=(1./(1.+np.exp(np.clip(-y[:,1],-40,40)))).round(5).tolist())
