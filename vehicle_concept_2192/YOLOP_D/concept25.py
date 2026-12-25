"""单相机兼容入口，不导入车辆控制或 ROS。"""
from pathlib import Path
import cv2
import numpy as np
import torch
from . import infer

class FastPredictor:

    @torch.inference_mode()
    def __init__(self, path=None, device='cuda', cuda_fusion='auto'):
        if path is not None and Path(path).resolve() != Path(__file__).with_name('b1.pth').resolve():
            raise ValueError('Use only the verified model inside this package')
        self.device = torch.device(device)
        self.native_fusion_channels = ()
        self.cuda_graph_error = None
        cv2.setNumThreads(1)
        torch.set_num_threads(2)
        self.net, self.meta = infer.load(self.device)
        self.graph = infer.Graph(self.net, True) if self.device.type == 'cuda' else None
        self.cuda_graph_active = self.graph is not None

    @torch.inference_mode()
    def predict(self, bgr, timings=None):
        infer.check(bgr)
        if self.graph is None:
            frame = torch.from_numpy(bgr[:, :, ::-1].transpose(2, 0, 1).copy()).float() / 255
            out = self.net([frame])
            masks = [out[k][0].argmax(0).numpy() for k in ('lane_logits', 'drivable_logits')]
            det = out['objects'][0]
        else:
            masks, det = self.graph.raw(bgr)
        return (bgr, masks[1] == 1, masks[0] > 0, {k: v.numpy() for k, v in det.items()})

Predictor=FastPredictor
if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--device',default='cuda' if torch.cuda.is_available() else 'cpu')
    args=parser.parse_args()
    model=FastPredictor(device=args.device)
    bgr=cv2.imread(str(Path(__file__).with_name('example.png')))
    _,ego,lane,det=model.predict(bgr)
    print('Single-pass',args.device,'ego',ego.sum(),'lane',lane.sum(),'objects',len(det['labels']))
