from collections import OrderedDict
import torch
from torch import nn
from torch.nn import functional as F
from torchvision.models import mobilenet_v3_large
from torchvision.models.detection import FCOS
from torchvision.models.detection.anchor_utils import AnchorGenerator
from torchvision.models.detection.fcos import FCOSHead
from torchvision.ops import FeaturePyramidNetwork
from torchvision.ops.feature_pyramid_network import LastLevelMaxPool
from torchvision.ops.misc import FrozenBatchNorm2d
LABELS = (1, 3, 10, 91)
FEATURE_LAYERS = (1, 3, 6, 12, 16)

def lane_conv(in_channels, out_channels):
    return nn.Sequential(nn.Conv2d(in_channels, out_channels, 3, padding=1, bias=False), nn.GroupNorm(8, out_channels), nn.ReLU(inplace=True))

class LaneDecoder(nn.Module):

    def __init__(self):
        super().__init__()
        channels = (16, 24, 40, 112, 960)
        widths = (16, 32, 48, 64, 96)
        self.lateral = nn.ModuleList((nn.Conv2d(c, w, 1) for c, w in zip(channels, widths)))
        self.fuse = nn.ModuleList((nn.Sequential(lane_conv(widths[i] + widths[i + 1], widths[i]), lane_conv(widths[i], widths[i])) for i in range(4)))
        self.output = nn.Conv2d(widths[0], 2, 1)

    def forward(self, features):
        skips = [layer(value) for layer, value in zip(self.lateral, features)]
        result = skips[-1]
        for index in range(3, -1, -1):
            result = F.interpolate(result, size=skips[index].shape[-2:], mode='bilinear', align_corners=False)
            result = self.fuse[index](torch.cat((result, skips[index]), 1))
        return self.output(result)

class ObjectPyramid(nn.Module):

    def __init__(self, width):
        super().__init__()
        self.out_channels = width
        self.fpn = FeaturePyramidNetwork([24, 40, 112, 960], width, extra_blocks=LastLevelMaxPool())

    def forward(self, features):
        return self.fpn(OrderedDict(((str(i), x) for i, x in enumerate(features[1:]))))

class SharedPerception(nn.Module):

    def __init__(self, min_size=360, max_size=640, width=32, depth=2):
        super().__init__()
        if min_size < 32 or max_size < min_size or width % 32 or (depth < 1):
            raise ValueError('Invalid image size or FCOS width/depth')
        self.config = dict(min_size=min_size, max_size=max_size, width=width, depth=depth)
        self.encoder = mobilenet_v3_large(weights=None, norm_layer=FrozenBatchNorm2d).features
        self.lane_head = LaneDecoder()
        anchors = AnchorGenerator(((4,), (8,), (16,), (32,), (64,)), ((1.0,),) * 5)
        self.detector = FCOS(ObjectPyramid(width), num_classes=4, anchor_generator=anchors, head=FCOSHead(width, 1, 4, num_convs=depth), min_size=min_size, max_size=max_size, score_thresh=0.05, nms_thresh=0.5, detections_per_img=100, topk_candidates=200)
        self.register_buffer('label_map', torch.tensor(LABELS, dtype=torch.long))

    def extract(self, tensor):
        features = []
        for index, layer in enumerate(self.encoder):
            tensor = layer(tensor)
            if index in FEATURE_LAYERS:
                features.append(tensor)
        return features

    def raw_heads(self, normalized_tensor):
        features = self.extract(normalized_tensor)
        lane = self.lane_head(features)
        maps = list(self.detector.backbone(features).values())
        return (lane, maps, self.detector.head(maps))

    def restore_lanes(self, logits, batch, native):
        logits = F.interpolate(logits, size=batch.tensors.shape[-2:], mode='bilinear', align_corners=False)
        return [F.interpolate(value[None, :, :size[0], :size[1]], size=original, mode='bilinear', align_corners=False)[0] for value, size, original in zip(logits, batch.image_sizes, native)]

    def prepare(self, images, targets=None):
        native = [image.shape[-2:] for image in images]
        converted = None
        if targets is not None:
            converted = []
            for row in targets:
                matches = row['labels'][:, None] == self.label_map[None]
                if not matches.any(1).all():
                    raise ValueError('Unsupported object target category')
                converted.append(dict(row, labels=matches.long().argmax(1)))
        batch, converted = self.detector.transform(images, converted)
        if targets is not None:
            for row, original, shape in zip(converted, native, batch.image_sizes):
                if 'ignore_boxes' in row:
                    scale = row['ignore_boxes'].new_tensor([shape[1] / original[1], shape[0] / original[0]] * 2)
                    row['ignore_boxes'] = row['ignore_boxes'] * scale
        return (batch, converted, native)

    def forward(self, images, *, detect=True):
        batch, _, native = self.prepare(images)
        features = self.extract(batch.tensors)
        lanes = self.restore_lanes(self.lane_head(features), batch, native)
        if not detect:
            return (lanes, [])
        maps = list(self.detector.backbone(features).values())
        outputs = self.detector.head(maps)
        anchors = self.detector.anchor_generator(batch, maps)
        sizes = [value.shape[-2] * value.shape[-1] for value in maps]
        split = {key: list(value.split(sizes, dim=1)) for key, value in outputs.items()}
        predictions = self.detector.postprocess_detections(split, [list(a.split(sizes)) for a in anchors], batch.image_sizes)
        for row in predictions:
            row['labels'] = self.label_map[row['labels']]
        predictions = self.detector.transform.postprocess(predictions, batch.image_sizes, native)
        return (lanes, predictions)
SourceScopedFCOSHead = FCOSHead

class ThreeHeadPerception(SharedPerception):

    def __init__(self, min_size=360, max_size=640, road_mode='separate'):
        super().__init__(min_size=min_size, max_size=max_size, width=32, depth=2)
        if road_mode not in ('separate', 'shared'):
            raise ValueError('road_mode must be separate or shared')
        self.config['road_mode'] = road_mode
        self.road_mode = road_mode
        self.detector.head = SourceScopedFCOSHead(32, 1, 4, num_convs=2)
        self.road_head = LaneDecoder() if road_mode == 'separate' else nn.Conv2d(16, 2, 1)

    def segmentation(self, features):
        if self.road_mode == 'separate':
            return (self.lane_head(features), self.road_head(features))
        from torch.nn import functional as F
        skips = [layer(value) for layer, value in zip(self.lane_head.lateral, features)]
        value = skips[-1]
        for i in range(3, -1, -1):
            value = F.interpolate(value, size=skips[i].shape[-2:], mode='bilinear', align_corners=False)
            value = self.lane_head.fuse[i](torch.cat((value, skips[i]), 1))
        return (self.lane_head.output(value), self.road_head(value))

    def raw_heads(self, normalized_tensor):
        features = self.extract(normalized_tensor)
        lane, road = self.segmentation(features)
        maps = list(self.detector.backbone(features).values())
        return (lane, road, maps, self.detector.head(maps))

    def forward(self, images, *, detect=True):
        batch, _, native = self.prepare(images)
        lane, road, maps, outputs = self.raw_heads(batch.tensors)
        lanes = self.restore_lanes(lane, batch, native)
        roads = self.restore_lanes(road, batch, native)
        predictions = []
        if detect:
            anchors = self.detector.anchor_generator(batch, maps)
            sizes = [m.shape[-2] * m.shape[-1] for m in maps]
            split = {k: list(v.split(sizes, dim=1)) for k, v in outputs.items()}
            predictions = self.detector.postprocess_detections(split, [list(a.split(sizes)) for a in anchors], batch.image_sizes)
            for row in predictions:
                row['labels'] = self.label_map[row['labels']]
            predictions = self.detector.transform.postprocess(predictions, batch.image_sizes, native)
        return {'lane_logits': lanes, 'drivable_logits': roads, 'objects': predictions}

class Context(nn.Module):

    def __init__(self):
        super().__init__()
        self.down = nn.Conv2d(96, 64, 1, bias=False)
        self.dilated = nn.ModuleList((nn.Conv2d(64, 64, 3, padding=d, dilation=d, groups=64, bias=False) for d in (2, 4, 6)))
        self.mix = nn.Conv2d(192, 64, 1, bias=False)
        self.row = nn.Conv2d(64, 64, (1, 3), padding=(0, 1), groups=64, bias=False)
        self.col = nn.Conv2d(64, 64, (3, 1), padding=(1, 0), groups=64, bias=False)
        self.up = nn.Conv2d(64, 96, 1, bias=False)

    def forward(self, x):
        z = self.down(x)
        combined = self.mix(torch.cat([branch(z) for branch in self.dilated], 1))
        return x + self.up((combined + self.row(z.mean(2, keepdim=True)) + self.col(z.mean(3, keepdim=True))).relu())

class LongContext(nn.Module):

    def __init__(self):
        super().__init__()
        self.in_proj = nn.Sequential(nn.Conv2d(64, 48, 1, bias=False), nn.GroupNorm(6, 48), nn.SiLU())
        rates = ((1, 2), (2, 5), (3, 9))
        self.wide = nn.ModuleList([nn.Conv2d(48, 32, 3, groups=4, padding=d, dilation=d) for d in rates])
        self.out_proj = nn.Sequential(nn.GroupNorm(8, 96), nn.SiLU(), nn.Conv2d(96, 64, 1))
        nn.init.zeros_(self.out_proj[2].weight)
        nn.init.zeros_(self.out_proj[2].bias)

    def forward(self, x):
        features = self.in_proj(x)
        y = torch.cat([layer(features) for layer in self.wide], dim=1)
        return x + self.out_proj(y)

class Corridor(nn.Module):

    def __init__(self, decoder):
        super().__init__()
        self.decoder = decoder
        self.readout = nn.Sequential(nn.Conv2d(48, 32, 3, padding=1, bias=False), nn.GroupNorm(4, 32), nn.SiLU(), nn.Conv2d(32, 32, (3, 9), padding=(1, 4), groups=32), nn.SiLU(), nn.Conv2d(32, 3, 1))
        self.register_buffer('prefix', torch.ones(144, 144).triu(), persistent=False)

    def predict(self, features):
        d = self.decoder
        skips = [layer(x) for layer, x in zip(d.lateral, features)]
        z = skips[-1]
        for i in range(3, -1, -1):
            up = F.interpolate(z, size=skips[i].shape[-2:], mode='bilinear', align_corners=False)
            z = d.fuse[i](torch.cat((up, skips[i]), 1))
            if i == 2:
                rows = self.readout(z).float()
        local = d.output(z)
        left, right, vis = rows.unbind(1)
        visible = vis.mean(-1, keepdim=True)
        entry = left.softmax(-1) @ self.prefix
        exit_ = right.softmax(-1) @ self.prefix.T
        support = entry * exit_ * visible.sigmoid()
        bias = F.interpolate((support[:, None] - 0.5) * 5, size=local.shape[-2:], mode='bilinear', align_corners=False)
        return (local + torch.cat((-bias, bias), 1), (left, right, visible))

    def forward(self, features):
        return self.predict(features)[0]

class Partition(nn.Module):
    """One existing road decoder. Reuse its stride-eight map to subdivide background."""

    def __init__(self, corridor):
        super().__init__()
        self.decoder = corridor.decoder
        self.readout = corridor.readout
        self.register_buffer('prefix', corridor.prefix, persistent=False)
        self.side = nn.Sequential(nn.Conv2d(48 + 40 + 112, 64, 1, bias=False), nn.GroupNorm(8, 64), nn.SiLU(), nn.Conv2d(64, 64, 3, padding=2, dilation=2, groups=4, bias=False), nn.GroupNorm(8, 64), nn.SiLU(), nn.Conv2d(64, 16, 3, padding=1), nn.PixelShuffle(4))

    def forward(self, features):
        d = self.decoder
        skips = [layer(x) for layer, x in zip(d.lateral, features)]
        z = skips[-1]
        for i in range(3, -1, -1):
            up = F.interpolate(z, size=skips[i].shape[-2:], mode='bilinear', align_corners=False)
            z = d.fuse[i](torch.cat((up, skips[i]), 1))
            if i == 2:
                rows = self.readout(z).float()
                mid = F.interpolate(features[3], size=z.shape[-2:], mode='bilinear', align_corners=False)
                neighbor = self.side(torch.cat((z, features[2], mid), 1))
        local = d.output(z)
        left, right, vis = rows.unbind(1)
        support = left.softmax(-1) @ self.prefix * (right.softmax(-1) @ self.prefix.T) * vis.mean(-1, keepdim=True).sigmoid()
        bias = F.interpolate((support[:, None] - 0.5) * 5, size=local.shape[-2:], mode='bilinear', align_corners=False)
        road = local + torch.cat((-bias, bias), 1)
        bg, ego = road.split(1, dim=1)
        other = bg + torch.minimum(neighbor.float(), bg - ego)
        return torch.cat((road, other), 1)

class GroundMap(nn.Module):

    def __init__(self, partition):
        super().__init__()
        self.partition = partition
        self.register_buffer('elevation', torch.zeros(1, 1, 320, 1))

    def forward(self, features):
        scores = self.partition(features)
        return torch.cat((scores[:, :2], scores[:, 2:] + self.elevation), 1)

class SpatialRelay(nn.Module):
    """在相邻、较远、再远的二维位置间传递消息，避免固定一组水平方向。"""

    def __init__(self):
        super().__init__()
        self.down = nn.Sequential(nn.Conv2d(64, 32, 1, bias=False), nn.GroupNorm(4, 32), nn.SiLU())
        self.shifts = nn.ModuleList([nn.Sequential(nn.Conv2d(32, 32, 3, dilation=d, padding=d, groups=4, bias=False), nn.GroupNorm(4, 32), nn.SiLU()) for d in (1, 3, 7)])
        self.read = nn.Conv2d(32, 64, 1)
        nn.init.zeros_(self.read.weight)
        nn.init.zeros_(self.read.bias)

    def forward(self, x):
        h = self.down(x)
        for m in self.shifts:
            h = h + m(h)
        return x + self.read(h)

from torchvision.ops import batched_nms,clip_boxes_to_image
def proposals(det, out, lengths, anchors, image_size, static=False):
    logit = out['cls_logits'][0].float()
    logits = logit.split(lengths)
    centers = out['bbox_ctrness'][0].float().split(lengths)
    if static:
        center = out['bbox_ctrness'][0].float().sigmoid()
        scores = (logit.sigmoid() * center).sqrt().split(lengths)
    else:
        blocks = [c.sigmoid() for c in centers]
        center = torch.cat(blocks)
        scores = [(z.sigmoid() * c).sqrt() for z, c in zip(logits, blocks)]
    reg = out['bbox_regression'][0].float()
    parts = []
    offset = 0
    for p, b, a in zip(scores, reg.split(lengths), anchors):
        flat = p.flatten()
        choices = flat
        if not static:
            kept = torch.where(flat > det.score_thresh)[0]
            choices = flat[kept]
        values, indices = choices.topk(min(choices.numel(), det.topk_candidates))
        if not static:
            indices = kept[indices]
        source = indices // 4
        box = clip_boxes_to_image(det.box_coder.decode(b[source], a[source]), image_size)
        parts.append(torch.cat([box, values[:, None], (indices % 4).float()[:, None], (source + offset).float()[:, None]], 1))
        offset += p.shape[0]
    return (torch.cat(parts), center.flatten())

def retain(det, rows):
    rows = rows[rows[:, 4] > det.score_thresh]
    keep = batched_nms(rows[:, :4], rows[:, 4], rows[:, 5].long(), det.nms_thresh)[:det.detections_per_img]
    return rows[keep]

class ScoredPerception(ThreeHeadPerception):

    def add_score(self, labels):
        self.shape_guard = False
        if isinstance(labels, dict):
            self.shape_guard = labels['shape_guard']
            labels = labels['classes']
        if labels != sorted(set(labels)) or not set(labels).issubset((1, 10, 91)):
            raise ValueError('Unrecognized score rows')
        if self.shape_guard:
            if 1 in labels:
                raise ValueError('Duplicate person calibration')
            self.person_shape = nn.Sequential(nn.Linear(4, 8), nn.SiLU(), nn.Linear(8, 1))
            self.register_buffer('slot_scale', torch.tensor([640 / 1137, 360 / 640] * 2), persistent=False)
        self.ids = [(1, 3, 10, 91).index(k) for k in labels]
        self.features = []
        if self.ids:
            self.recheck = nn.Conv2d(32, len(labels), 3, padding=1)
            self.detector.head.classification_head.cls_logits.register_forward_pre_hook(self._capture)

    def _capture(self, layer, args):
        self.features.append(args[0])

    def raw_heads(self, x):
        self.features.clear()
        return super().raw_heads(x)

    def proposals_with_score(self, out, lengths, anchors, shape, static=False):
        candidates, center = proposals(self.detector, out, lengths, anchors, shape, static)
        idx = candidates[:, 6].long()
        value = candidates[:, 4]
        if self.ids:
            if len(self.features) != len(lengths):
                raise RuntimeError('FCOS tap mismatch')
            z = torch.cat([self.recheck(v)[0].float().flatten(1) for v in self.features], 1)
            self.features.clear()
            new_score = (z[:, idx].sigmoid() * center[idx][None]).sqrt()
            for ch, label in enumerate(self.ids):
                value = torch.where(candidates[:, 5] == label, new_score[ch], value)
        if self.shape_guard:
            prior = out['cls_logits'][0, idx, 0].float()
            ctr = center[idx]
            boxes = candidates[:, :4] * self.slot_scale.float()
            size = (boxes[:, 2:] - boxes[:, :2]).clamp(min=1.0)
            height = size[:, 1]
            x = torch.stack(((prior + 2.0) * 0.5, 2.0 * ctr - 1.0, (height / size[:, 0]).log() - 0.8, (height / 36.0).log()), 1)
            delta = self.person_shape(x.to(self.person_shape[0].weight.dtype)).squeeze(-1).float()
            score = ((prior + 5.0 * torch.tanh(0.2 * delta)).sigmoid() * ctr).sqrt()
            value = torch.where(candidates[:, 5] == 0, torch.minimum(value, score), value)
        return torch.cat((candidates[:, :6], value[:, None]), 1)

    def detections(self, rows, scale, labels):
        keep = retain(self.detector, rows)
        if keep.shape[1] == 9:
            # Do not give a fragment a second promotion inside a detected person.
            # Strong original detections and non-overlapping pedestrians are unchanged.
            add = (keep[:, 5] == 0) & (keep[:, 6] >= .50) & (keep[:, 8] < .50)
            if add.any():
                person = (keep[:, 5] == 0) & (keep[:, 6] >= .50)
                ia = torch.where(add)[0]
                ib = torch.where(person)[0]
                a, b = keep[ia, :4], keep[ib, :4]
                area = lambda r: (r[:, 2:]-r[:, :2]).prod(1)
                cross = (torch.minimum(a[:, None, 2:], b[:, 2:]) - torch.maximum(a[:, None, :2], b[:, :2])).clamp_min(0).prod(2)
                inside = cross >= .70 * torch.minimum(area(a)[:, None],area(b))
                cx = (a[:, 0]+a[:, 2])*.5
                dx = (b[:, 0]+b[:, 2])*.5
                centred = (cx[:, None]-dx).abs()*2 < torch.minimum((a[:, 2]-a[:, 0])[:, None],b[:, 2]-b[:, 0])
                stronger = keep[ib, 8] > keep[ia, 8][:, None]
                restore = (inside & centred & stronger).any(1)
                keep[ia, 6] = torch.where(restore, keep[ia, 8], keep[ia, 6])
        if keep.shape[1] >= 8 and keep[:, 7].any():
            keep = keep.clone()
            keep[:, 5] = torch.where(keep[:, 7] > 0, 3., keep[:, 5])
            cone = torch.where(keep[:, 5] == 3)[0]
            use = keep[:, 5] != 3
            use[cone[batched_nms(keep[cone, :4], keep[cone, 6], keep[cone, 5].long(), self.detector.nms_thresh)]] = True
            keep = keep[use]
        boxes = keep[:, :4] * scale
        scores = keep[:, 6]
        ids = labels[keep[:, 5].long()]
        order = scores.argsort(descending=True, stable=True)
        order = order[scores[order] > self.detector.score_thresh]
        return dict(boxes=boxes[order], labels=ids[order], scores=scores[order])

    @torch.inference_mode()
    def forward(self, images, detect=True):
        if len(images) != 1:
            raise ValueError('Single front camera input required')
        batch, _, native = self.prepare(images)
        lane, road, maps, outputs = self.raw_heads(batch.tensors)
        objects = []
        if detect:
            size = batch.image_sizes[0]
            lengths = [m.shape[-2] * m.shape[-1] for m in maps]
            anchors = self.detector.anchor_generator(batch, maps)[0].split(lengths)
            rows = self.proposals_with_score(outputs, lengths, anchors, size)
            rows = self.verify(rows, maps, images[0][None], size)
            if not torch.isfinite(rows).all():
                raise ValueError('Invalid FCOS output')
            scale = rows.new_tensor([native[0][1] / size[1], native[0][0] / size[0]] * 2)
            objects.append(self.detections(rows, scale, self.label_map))
        self.features.clear()
        return dict(lane_logits=self.restore_lanes(lane, batch, native), drivable_logits=self.restore_lanes(road, batch, native), objects=objects)
class LocalPerception(ScoredPerception):

    def add_score(self, labels):
        super().add_score(labels)
        if not self.shape_guard or labels.get('local_channels') != 8:
            raise ValueError('Unrecognized feature projection')
        if not self.ids:
            self.detector.head.classification_head.cls_logits.register_forward_pre_hook(self._capture)
        self.recheck = nn.Conv2d(32, len(self.ids) + 8, 3, padding=1)
        self.identity = Identity('rgb')
        self.sample = ContextSample()
        self.register_buffer('empty_refs', torch.zeros((213, 384)))
        self.register_buffer('limits', torch.zeros(213))

    def proposals_with_score(self, out, lengths, anchors, shape, static=False):
        rows, center = proposals(self.detector, out, lengths, anchors, shape, static)
        if len(self.features) != len(lengths):
            raise RuntimeError('FCOS tap mismatch')
        z = torch.cat([self.recheck(v)[0].flatten(1) for v in self.features], 1)
        self.features.clear()
        idx = rows[:, 6].long()
        ctr = center[idx]
        value = rows[:, 4]
        tapped = z[:, idx]
        if self.ids:
            score = (tapped[:-8].float().sigmoid() * ctr[None]).sqrt()
            for j, k in enumerate(self.ids):
                value = torch.where(rows[:, 5] == k, score[j], value)
        prior = out['cls_logits'][0, idx, 0].float()
        boxes = rows[:, :4] * self.slot_scale.float()
        size = (boxes[:, 2:] - boxes[:, :2]).clamp(min=1.0)
        h = size[:, 1]
        attrs = torch.stack(((prior + 2.0) * 0.5, 2.0 * ctr - 1.0, (h / size[:, 0]).log() - 0.8, (h / 36.0).log()), 1)
        feat = self.person_shape[0](attrs.to(self.person_shape[0].weight.dtype)) + tapped[-8:].T
        delta = self.person_shape[2](self.person_shape[1](feat)).squeeze(-1).float()
        score = ((prior + 5.0 * torch.tanh(0.2 * delta)).sigmoid() * ctr).sqrt()
        value = torch.where(rows[:, 5] == 0, torch.minimum(value, score), value)
        return torch.cat((rows[:, :6], value[:, None]), 1)

    def verify(self, rows, maps, image, size):
        ids = rows[:, 4].topk(min(192, rows.shape[0])).indices
        picked = rows[ids]
        x = self.sample(image, maps, picked, size[1], size[0])
        cls = picked[:, 5]
        primary = picked[:, 6]
        z = self.identity(x.to(self.empty_refs.dtype)).float()
        other = torch.cat([z[:, :2], z[:, 3:4]], 1)
        cone = z[:, 2] - torch.logsumexp(other, 1) >= 3.9
        reassign = (cls == 1) & (primary >= .30) & ((picked[:, 3]-picked[:, 1])*(360./size[0]) >= 64) & cone
        local = support(x, 'context')
        match = (2*local @ self.empty_refs.float().T + self.limits.float()).amax(1) - local.square().sum(1)
        false_alarm = (cls == 0) & (primary >= .285) & (match > 0)
        rescue = (cls == 0) & (primary >= .30) & (z[:, 4] >= 6.41296875)
        value = torch.where(false_alarm, 0., primary)
        value = torch.where(rescue, torch.maximum(primary, torch.full_like(primary, .52)), value)
        conflict = (cls == 0) & (z[:, 4] < -11.3796875) & (z[:, 2] - torch.logsumexp(other, 1) >= 3.9)
        value = torch.where(conflict, 0., value)
        scores = rows[:, 6].scatter(0, ids, value)
        change = torch.zeros_like(scores).scatter(0, ids, reassign.float())
        return torch.cat((rows[:, :6], scores[:, None], change[:, None], rows[:, 6:7]), 1)

"""One encoder. RGB detail and three ROI scales follow the Joint RGB M5 presence design."""
import torch
from torch import nn
from torch.nn import functional as F


class ContextSample(nn.Module):
    def __init__(self):
        super().__init__()
        def grid(h,w):
            y,x=torch.meshgrid((torch.arange(h)+.5)/h-.5,(torch.arange(w)+.5)/w-.5,indexing='ij')
            return torch.stack((x,y),2).flatten(0,1)
        self.register_buffer('rgb_grid',grid(12,8),persistent=False)
        self.register_buffer('roi_grid',torch.cat([grid(2,2)*1.25,grid(2,2)*3.4]),persistent=False)
        self.register_buffer('outer_grid',grid(2,2)*5.,persistent=False)

    def forward(self,image,maps,rows,sw,sh):
        b=rows[:,:4].float()
        center=(b[:,2:]+b[:,:2])*.5
        size=(b[:,2:]-b[:,:2]).clamp_min(1)
        def sample(m,grid,w,h):
            loc=center[:,None,:]+size[:,None,:]*grid.float()
            coords=torch.stack([loc[:,:,0]*(2./w)-1,loc[:,:,1]*(2./h)-1],2)
            return F.grid_sample(m,coords[None].to(m.dtype),align_corners=False,padding_mode='border')[0].permute(1,0,2).float()
        pix=sample(image,self.rgb_grid,sw,sh)
        detail=((pix-pix.mean(2,keepdim=True))*7.).flatten(1)
        local,surround=sample(maps[0],self.roi_grid,maps[0].shape[-1]*4,maps[0].shape[-2]*4).split(4,2)
        far=sample(maps[1],self.outer_grid,maps[1].shape[-1]*8,maps[1].shape[-2]*8)
        w,h=size.unbind(1)
        attr=torch.stack([rows[:,4]*3.,rows[:,6]*3.,(w/64).log(),(h/64).log(),(w/h).log(),
                          (rows[:,5]==0).float(),(rows[:,5]==1).float(),(rows[:,5]==3).float()],1)
        def block(x):return F.normalize(x.flatten(1),dim=1)*5.
        return torch.cat([block(local),attr,detail,block(surround),block(far)],1)


"""Read only original ROI appearance, context and shape. No detector class or score."""
import torch
from torch import nn
from torch.nn import functional as F

def support(x,mode):
    a=x[:,:128]
    if mode=='context':return torch.cat([a,x[:,424:]*.55],1)
    if mode=='rgb':return torch.cat([a,x[:,424:]*.55,F.normalize(x[:,136:424],dim=1)*2],1)
    return a


class Identity(nn.Module):
    def __init__(self,mode):
        super().__init__()
        self.mode=mode
        def block(a,b):
            return nn.Sequential(nn.Linear(a,b),nn.LayerNorm(b),nn.SiLU(),nn.Dropout(.15))
        self.local=block(131,64)
        self.outer=block(256,64)
        self.rgb=block(288,64)
        self.fc=nn.Sequential(*block(192,96),nn.Linear(96,7))

    def forward(self,x):
        local=self.local(torch.cat([x[:,:128],x[:,130:133]],1))
        around=self.outer(x[:,424:]) if self.mode!='local' else torch.zeros_like(local)
        color=self.rgb(x[:,136:424]) if self.mode=='rgb' else torch.zeros_like(local)
        return self.fc(torch.cat([local,around,color],1))
