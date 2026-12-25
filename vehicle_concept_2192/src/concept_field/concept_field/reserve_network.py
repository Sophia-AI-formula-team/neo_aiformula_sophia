"""每个候选读取自身轨迹与所有可行轨迹的汇总。只接受硬约束已筛过的集合。"""
import numpy as np
import json
from pathlib import Path
from .path_value import Value
from .trajectory_features import values
from .abort27 import signal

class Routes:
    def __init__(self,file=None):
        self.inputs=Value()
        data=json.loads(Path(file or Path(__file__).with_name('route_network.json')).read_bytes())
        self.version=data['version'];self.digest=data['fit']
        # 是否使用同一套空路与交互网络，由训练输入声明。
        self.complete=bool(data.get('all_candidates',False))
        self.params={k:np.asarray(v,float)for k,v in data['params'].items()}
        sizes={'mean':(170,),'std':(170,),'encode.weight':(48,170),'encode.bias':(48,),
               'per.weight':(32,48),'per.bias':(32,),'context.weight':(32,48),
               'head.weight':(3,32),'head.bias':(3,),'skip.weight':(3,170)}
        if set(sizes)!=set(self.params) or any(x.shape!=sizes[k]or not np.isfinite(x).all()for k,x in self.params.items()) or np.min(self.params['std'])<=0:
            raise ValueError('trajectory model dimensions')
        self.low=None
        if 'low_speed' in data:
            spec=data['low_speed']
            self.anchor=float(spec['anchor'])
            self.empty_extension=bool(spec.get('empty_only',False))
            low={k:np.asarray(v,float)for k,v in spec['weights'].items()}
            shape={'mean':(170,),'std':(170,),'encode.weight':(40,170),'encode.bias':(40,),
                   'per.weight':(24,40),'per.bias':(24,),'ctx.weight':(24,40),
                   'out.weight':(1,24),'out.bias':(1,),'skip.weight':(1,170)}
            if (set(low)!=set(shape) or any(a.shape!=shape[k] or not np.isfinite(a).all()for k,a in low.items())
                    or np.min(low['std'])<=0 or not np.isfinite(self.anchor) or not self.complete):
                raise ValueError('low-speed model dimensions')
            self.low=low

    def adjustment(self,features):
        # 训练时从同一车姿重新推算不同速度上限的可行集。只学习排序变化，不改变几何筛选与执行命令。
        p=self.low
        z=np.clip((features-p['mean'])/p['std'],-5.,5.)
        enc=np.maximum(z@p['encode.weight'].T+p['encode.bias'],0.)
        c=enc.mean(0)@p['ctx.weight'].T
        a=np.maximum(enc@p['per.weight'].T+c+p['per.bias'],0.)
        return (a@p['out.weight'].T+p['out.bias']+z@p['skip.weight'].T)[:,0]
    def output(self,features):
        p=self.params;z=np.clip((features-p['mean'])/p['std'],-5.,5.)
        enc=np.maximum(z@p['encode.weight'].T+p['encode.bias'],0.)
        c=enc.mean(0)@p['context.weight'].T
        decision=np.maximum(enc@p['per.weight'].T+c+p['per.bias'],0.)
        y=decision@p['head.weight'].T+p['head.bias']+z@p['skip.weight'].T
        if (self.low is not None and len(y) and features[0,4]<self.anchor and
                not (self.empty_extension and features[0,66])):
            y[:,0]+=(self.anchor-features[0,4])*self.adjustment(features)
        return y
    def rank(self,prior,d,p,seen,model,age):
        raw,feats=values(prior,d,p,seen,model,age,self.inputs,complete=self.complete)
        if feats is None:
            a=self.inputs.outputs(raw)
            return a[:,0],dict(network=self.inputs.version,interaction=False)
        y=self.output(np.column_stack([feats,signal(d,p,seen,model,age)]))
        return y[:,0],dict(network=self.version,interaction=bool(raw[0,66]),
            forecast_gap=y[:,2].round(4).tolist(),risk=(1./(1.+np.exp(np.clip(-y[:,1],-40,40)))).round(5).tolist())
