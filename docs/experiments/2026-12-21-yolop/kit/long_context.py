"""单次共享编码，低分辨率残差块。兼容 Python 3.8 车载解释器。"""
import torch
from torch import nn


class LongContext(nn.Module):
    def __init__(self):
        super().__init__()
        self.in_proj=nn.Sequential(nn.Conv2d(64,48,1,bias=False),nn.GroupNorm(6,48),nn.SiLU())
        rates=((1,2),(2,5),(3,9))
        self.wide=nn.ModuleList([nn.Conv2d(48,32,3,groups=4,padding=d,dilation=d) for d in rates])
        self.out_proj=nn.Sequential(nn.GroupNorm(8,96),nn.SiLU(),nn.Conv2d(96,64,1))
        nn.init.zeros_(self.out_proj[2].weight)
        nn.init.zeros_(self.out_proj[2].bias)

    def forward(self,x):
        features=self.in_proj(x)
        y=torch.cat([layer(features) for layer in self.wide],dim=1)
        return x+self.out_proj(y)


def extend(head):
    if len(head.fuse)!=4 or len(head.fuse[3])!=2 or len(head.state_dict())!=36:
        raise ValueError("Unexpected A3 decoder before extension")
    block=LongContext().to(next(head.parameters()).device)
    if sum(x.numel() for x in block.parameters())!=20032:
        raise ValueError("Unexpected number of context parameters")
    head.fuse[3].add_module("2",block)
    if len(head.state_dict())!=49:
        raise ValueError("Unexpected decoder after extension")
    return head.eval()


def set_lane(head,weights):
    if len(weights)==49:
        extend(head)
    elif len(weights)!=36:
        raise ValueError("Experimental head is incompatible with the single encoder")
    head.load_state_dict(weights,strict=True)
    return head.eval()


def verify_and_install(net,payload):
    # 先载入原车 V14，再检查新包中所有共享参数，最后仅替换车道部分。
    installed=net.state_dict()
    frozen={k for k in installed if not k.startswith("lane_head.")}
    if len(frozen)!=292 or frozen!={k for k in payload if not k.startswith("lane_head.")}:
        raise ValueError("Incorrect shared parameter set")
    for name in frozen:
        a,b=installed[name].cpu(),payload[name].cpu()
        if a.dtype!=b.dtype or a.shape!=b.shape or not torch.equal(a,b):
            raise ValueError("Unexpected change to "+name)
    weights={k[len("lane_head."):]:v for k,v in payload.items() if k.startswith("lane_head.")}
    if any(not torch.isfinite(x).all() for x in weights.values()):
        raise ValueError("Non-finite parameters")
    set_lane(net.lane_head,weights)
    for k,t in net.lane_head.state_dict().items():
        if t.dtype!=weights[k].dtype or not torch.equal(t.cpu(),weights[k].cpu()):
            raise ValueError("Inconsistent lane parameter "+k)
    return net.eval()
