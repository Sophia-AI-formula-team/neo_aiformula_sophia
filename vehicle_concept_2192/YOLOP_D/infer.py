"""One BGR image -> lane, ego, adjacent (all mono8), original FCOS classes."""
import argparse
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
import torch
from torch import nn
from torchvision.ops import batched_nms, clip_boxes_to_image
if __package__:
    from .network import LocalPerception as ThreeHeadPerception, Context, Corridor, Partition, LongContext, GroundMap, SpatialRelay
else:
    from network import LocalPerception as ThreeHeadPerception, Context, Corridor, Partition, LongContext, GroundMap, SpatialRelay
ROOT = Path(__file__).resolve().parent

def load(device):
    meta = json.loads((ROOT / 'model.json').read_text(encoding='utf8'))
    path = ROOT / 'b1.pth'
    if hashlib.sha256(path.read_bytes()).hexdigest() != meta['sha256']:
        raise ValueError('Model hash mismatch')
    net = ThreeHeadPerception(640, 1152, 'separate')
    net.lane_head.fuse[3].append(LongContext())
    net.lane_head.fuse[3].append(SpatialRelay())
    road = net.road_head
    road.lateral[-1] = nn.Sequential(road.lateral[-1], Context())
    if meta['road'] != 'ground':
        raise ValueError('Invalid road profile')
    net.road_head = GroundMap(Partition(Corridor(road)))
    net.add_score(meta['recheck_labels'])
    net.load_state_dict(torch.load(path, map_location='cpu', weights_only=True), strict=True)
    torch.backends.cuda.matmul.allow_tf32 = False
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cudnn.benchmark = False
    return (net.to(device).eval().requires_grad_(False), meta)

def check(bgr):
    if not isinstance(bgr, np.ndarray) or bgr.dtype != np.uint8 or bgr.shape != (360, 640, 3):
        raise ValueError('Expected BGR uint8 640x360 undistorted camera')

def output(masks, boxes, labels, scores):
    lane, road = masks
    objects = [dict(label_id=k, box_xyxy=b, score=s) for k, b, s in zip(labels.tolist(), boxes.tolist(), scores.tolist())]
    return (lane * 255, (road == 1).astype(np.uint8) * 255, (road == 2).astype(np.uint8) * 255, objects)

@torch.inference_mode()
def predict(model, bgr):
    check(bgr)
    if isinstance(model, Graph):
        return model(bgr)
    x = torch.from_numpy(bgr[:, :, ::-1].transpose(2, 0, 1).copy()).to(next(model.parameters()).device).float() / 255
    raw = model([x])
    masks = torch.stack([raw[k][0].argmax(0) for k in ('lane_logits', 'drivable_logits')]).byte().cpu().numpy()
    obj = raw['objects'][0]
    good = obj['scores'] >= 0.5
    return output(masks, *(obj[k][good].cpu() for k in ('boxes', 'labels', 'scores')))

class Graph:
    """Fixed single-camera execution. One model only, no frame history."""

    @torch.inference_mode()
    def __init__(self, net, fast=False):
        self.net = net
        device = next(net.parameters()).device
        if device.type != 'cuda':
            raise ValueError('CUDA required for graph')
        self.image = torch.zeros((360, 640, 3), dtype=torch.uint8, device=device)
        self.batch, _, self.native = net.prepare([self.image.permute(2, 0, 1).float()])
        _, _, maps, _ = net.raw_heads(self.batch.tensors)
        self.sizes = self.batch.image_sizes
        self.lengths = [v.shape[-2] * v.shape[-1] for v in maps]
        self.anchors = net.detector.anchor_generator(self.batch, maps)[0].split(self.lengths)
        self.mean = torch.tensor(net.detector.transform.image_mean, device=device)[:, None, None]
        self.std = torch.tensor(net.detector.transform.image_std, device=device)[:, None, None]
        self.fast = fast
        if fast:
            net.half().to(memory_format=torch.channels_last)
            part = net.road_head.partition
            part.prefix = part.prefix.float()
        self.labels = net.label_map.cpu()
        self.scale = torch.tensor([640 / self.sizes[0][1], 360 / self.sizes[0][0]] * 2)
        stream = torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(stream):
            for _ in range(5):
                self.forward()
        torch.cuda.current_stream().wait_stream(stream)
        self.graph = torch.cuda.CUDAGraph()
        with torch.cuda.graph(self.graph, stream=stream):
            self.masks, self.rows = self.forward()

    def forward(self):
        net = self.net
        x = self.image.flip(-1).permute(2, 0, 1).contiguous().float() / 255
        rgb = x[None]
        x = (x - self.mean) / self.std
        x = nn.functional.interpolate(x[None], size=self.sizes[0], mode='bilinear', align_corners=False)
        x = nn.functional.pad(x, (0, self.batch.tensors.shape[-1] - self.sizes[0][1], 0, 0))
        if self.fast:
            x = x.half().contiguous(memory_format=torch.channels_last)
        lane, road, maps, obj = net.raw_heads(x)

        def resize(z):
            return net.restore_lanes(z.float(), self.batch, self.native)[0].argmax(0)
        masks = torch.stack([resize(lane), resize(road)]).byte()
        rows = net.proposals_with_score(obj, self.lengths, self.anchors, self.sizes[0], True)
        return (masks, net.verify(rows, maps, rgb, self.sizes[0]))

    @torch.inference_mode()
    def raw(self, bgr):
        self.image.copy_(torch.from_numpy(np.ascontiguousarray(bgr)))
        self.graph.replay()
        rows = self.rows.cpu()
        masks = self.masks.cpu().numpy()
        if not torch.isfinite(rows).all():
            raise ValueError('Invalid FCOS output')
        return (masks, self.net.detections(rows, self.scale, self.labels))

    @torch.inference_mode()
    def __call__(self, bgr):
        masks, det = self.raw(bgr)
        good = det['scores'] >= 0.5
        return output(masks, *(det[k][good] for k in ('boxes', 'labels', 'scores')))

def runner(device, mode):
    net, meta = load(device)
    if mode not in ('eager', 'graph', 'fast'):
        raise ValueError(mode)
    if mode != 'eager':
        net = Graph(net, mode == 'fast')
    return (net, meta)
if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('image', nargs='?', type=Path, default=ROOT / 'example.png')
    p.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    p.add_argument('--mode', choices=['eager', 'graph', 'fast'], default='eager')
    p.add_argument('--out', type=Path, default=ROOT / 'preview')
    a = p.parse_args()
    model, meta = runner(a.device, a.mode)
    im = cv2.imread(str(a.image))
    lane, ego, adj, objects = predict(model, im)
    v = im.copy()
    for m, c in [(ego, (210, 155, 0)), (adj, (160, 65, 213))]:
        v[m > 0] = v[m > 0] * 0.5 + np.array(c) * 0.5
    v[lane > 0] = (65, 255, 145)
    for item in objects:
        x, y, u, w = map(round, item['box_xyxy'])
        cv2.rectangle(v, (x, y), (u, w), (50, 175, 250), 2)
    a.out.mkdir(parents=True, exist_ok=True)
    for key, mask in [('lane', lane), ('ego', ego), ('adjacent', adj), ('overlay', v)]:
        if not cv2.imwrite(str(a.out / (key + '.png')), mask):
            raise IOError(key)
    (a.out / 'objects.json').write_text(json.dumps(objects, allow_nan=False), encoding='utf8')
    print(meta['model'], a.device, a.mode, 'objects', len(objects))
