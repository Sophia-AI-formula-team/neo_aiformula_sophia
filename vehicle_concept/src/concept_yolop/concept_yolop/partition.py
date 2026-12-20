"""One BGR image -> lane, ego, adjacent (all mono8), original FCOS classes."""
import argparse
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
import torch
from torch import nn
from torchvision.ops import batched_nms,clip_boxes_to_image
from .partition_model import ThreeHeadPerception, Context, Corridor, Partition, LongContext, GroundMap

from .weights import verify_profile
class Graph:
    """Fixed single-camera execution. One model only, no frame history."""
    @torch.inference_mode()
    def __init__(self,net,fast=False):
        self.net=net
        device=next(net.parameters()).device
        if device.type!='cuda':raise ValueError('CUDA required for graph')
        self.image=torch.zeros((360,640,3),dtype=torch.uint8,device=device)
        self.batch,_,self.native=net.prepare([self.image.permute(2,0,1).float()])
        _,_,maps,_=net.raw_heads(self.batch.tensors)
        self.sizes=self.batch.image_sizes
        self.lengths=[v.shape[-2]*v.shape[-1] for v in maps]
        self.anchors=net.detector.anchor_generator(self.batch,maps)[0].split(self.lengths)
        self.mean=torch.tensor(net.detector.transform.image_mean,device=device)[:,None,None]
        self.std=torch.tensor(net.detector.transform.image_std,device=device)[:,None,None]
        self.fast=fast
        if fast:
            net.half().to(memory_format=torch.channels_last)
            part=net.road_head.partition
            part.prefix=part.prefix.float()
        self.labels=net.label_map.cpu()
        self.scale=torch.tensor([640/self.sizes[0][1],360/self.sizes[0][0]]*2)
        stream=torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(stream):
            for _ in range(5):self.forward()
        torch.cuda.current_stream().wait_stream(stream)
        self.graph=torch.cuda.CUDAGraph()
        with torch.cuda.graph(self.graph,stream=stream):
            self.masks,self.rows=self.forward()

    def forward(self):
        net=self.net
        x=self.image.flip(-1).permute(2,0,1).contiguous().float()/255
        x=(x-self.mean)/self.std
        x=nn.functional.interpolate(x[None],size=self.sizes[0],mode='bilinear',align_corners=False)
        x=nn.functional.pad(x,(0,self.batch.tensors.shape[-1]-self.sizes[0][1],0,0))
        if self.fast:x=x.half().contiguous(memory_format=torch.channels_last)
        lane,road,_,obj=net.raw_heads(x)
        def resize(z):
            return net.restore_lanes(z.float(),self.batch,self.native)[0].argmax(0)
        masks=torch.stack([resize(lane),resize(road)]).byte()
        # 每层定长 top-k，避免变长筛选反复同步 CPU/GPU；低分候选不会抑制高分框。
        prob=(obj['cls_logits'][0].float().sigmoid()*obj['bbox_ctrness'][0].float().sigmoid()).sqrt()
        regs=obj['bbox_regression'][0].float()
        rows=[]
        for p,b,a in zip(prob.split(self.lengths),regs.split(self.lengths),self.anchors):
            score,idx=p.flatten().topk(min(p.numel(),net.detector.topk_candidates))
            src=idx//p.shape[1]
            boxes=net.detector.box_coder.decode(b[src],a[src])
            boxes=clip_boxes_to_image(boxes,self.sizes[0])
            rows.append(torch.cat((boxes,score[:,None],(idx%p.shape[1])[:,None]),1))
        return masks,torch.cat(rows)


class PartitionPredictor:
    """Adapt the frozen P16/P17 package to the Field input contract. Keep low confidence boxes."""
    def __init__(self,path,device):
        self.device=torch.device(device)
        self.native_fusion_channels=()
        self.cuda_graph_error=None
        with Path(path).open('rb') as f:
            self.profile=verify_profile(f)
            weights=torch.load(f,map_location='cpu',weights_only=True)
        if self.profile not in ('P16','P17'):raise ValueError('Unexpected partition model')
        m=ThreeHeadPerception(640,1152,'separate')
        m.lane_head.fuse[3].append(LongContext())
        road=m.road_head
        road.lateral[-1]=nn.Sequential(road.lateral[-1],Context())
        m.road_head=GroundMap(Partition(Corridor(road)))
        m.load_state_dict(weights,strict=True)
        torch.backends.cuda.matmul.allow_tf32=False
        torch.backends.cudnn.allow_tf32=False
        torch.backends.cudnn.benchmark=False
        cv2.setNumThreads(1)
        torch.set_num_threads(2)
        self.net=m.to(self.device).eval().requires_grad_(False)
        self.graph=Graph(self.net,True) if self.device.type=='cuda' else None
        self.cuda_graph_active=self.graph is not None

    @torch.inference_mode()
    def predict(self,bgr,timings=None):
        if bgr.shape!=(360,640,3) or bgr.dtype!=np.uint8:raise ValueError('camera_size')
        g=self.graph
        if g is None:
            x=torch.from_numpy(bgr[:,:,::-1].transpose(2,0,1).copy()).float()/255
            out=self.net([x])
            masks=[out[k][0].argmax(0).numpy()for k in ('lane_logits','drivable_logits')]
            det={k:v.numpy()for k,v in out['objects'][0].items()}
        else:
            g.image.copy_(torch.from_numpy(np.ascontiguousarray(bgr)))
            g.graph.replay()
            rows=g.rows.cpu()
            masks=g.masks.cpu().numpy()
            if not torch.isfinite(rows).all():raise ValueError('invalid detection')
            det=g.net.detector
            rows=rows[rows[:,4]>det.score_thresh]
            boxes,scores,labels=rows[:,:4],rows[:,4],rows[:,5].long()
            keep=batched_nms(boxes,scores,labels,det.nms_thresh)[:det.detections_per_img]
            det=dict(boxes=(boxes[keep]*g.scale).numpy(),scores=scores[keep].numpy(),labels=g.labels[labels[keep]].numpy())
        return bgr,masks[1]==1,masks[0]>0,det
