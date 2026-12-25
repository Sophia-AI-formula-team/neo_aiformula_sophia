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
