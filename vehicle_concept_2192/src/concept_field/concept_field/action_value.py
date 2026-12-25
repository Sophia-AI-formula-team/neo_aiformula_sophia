"""离线从闭环结果学习的可行集排序器。推理层没有路径编号、模型标签、赛道坐标或场次输入。"""
import numpy as np
import json
from pathlib import Path
from .path_value import Value,features
from .path_choices import summary,context

def weights(x,net):
    x=np.clip((x-net['mean'])/net['std'],-4.,4.)
    z=np.maximum(x@net['input.weight'].T+net['input.bias'],0.)
    return net['base']+z@net['out.weight'].T+net['out.bias']

class Actions:
    def __init__(self,file=None):
        self.net=Value()
        path=file or Path(__file__).with_name('action_value.json')
        data=json.loads(Path(path).read_bytes())
        self.version=data['version']
        self.policy={k:np.asarray(x,float)for k,x in data['policy'].items()}
        self.digest=data['fit']
        sizes={'base':(22,), 'input.weight':(24,100),'input.bias':(24,),
               'out.weight':(22,24),'out.bias':(22,),'mean':(100,),'std':(100,)}
        if set(sizes)!=set(self.policy) or any(v.shape!=sizes[k] or not np.isfinite(v).all() for k,v in self.policy.items()) or (self.policy['std']<=0.).any():
            raise ValueError('route score dimensions')
    def rank(self,prior,d,p,seen,model,age):
        v=self.net
        raw=features(prior,d,p,seen,model,age,128)
        details={}
        z=v.outputs(raw,details)
        q=z[:,0]
        if raw[0,66]:
            span=summary(raw,d,prior,v)
            ctx=context(raw,span)
            w=weights(ctx,self.policy)
            q=span@w
            best=int(np.argmax(q))
            details.update(terms=np.round(span[best]*w,5).tolist())
        return q,dict(**details,network=self.version,interaction=bool(raw[0,66]),prior=prior.round(5).tolist(),
             risk=(1./(1.+np.exp(np.clip(-z[:,1],-40,40)))).round(5).tolist(),
             progress_rate=z[:,2].round(5).tolist())
