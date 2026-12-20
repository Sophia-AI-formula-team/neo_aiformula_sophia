"""独立感知加载器和无 ROS 的现场核对。单模型推理，顺序对照。"""
import argparse
import gc
import hashlib
import json
import os
from pathlib import Path
import sys
import time

from field_contract import (CTX,ROOT,SITE,STD,WEIGHT,baseline,check,digest,directory,read,
                            require,stock,verify_kit)


def sha(array):
    return hashlib.sha256(array.tobytes()).hexdigest()


def configure(root,device):
    import cv2
    import torch
    if root==ROOT/"offline_base":
        sys.path.insert(0,str((root/SITE).parent))
    import yolop_a3_runtime as a3
    require(Path(a3.__file__).resolve().parent==(root/SITE).resolve(),
            "Use the installed A3 venv. Unexpected runtime at "+str(a3.__file__))
    if device=="cuda":
        require(torch.cuda.is_available(),"CUDA unavailable")
    # 所有档位使用同一数学模式，包括独立对照 V14。
    torch.backends.cudnn.benchmark=False
    torch.backends.cudnn.allow_tf32=False
    torch.backends.cuda.matmul.allow_tf32=False
    cv2.setNumThreads(1)
    if device=="cpu":
        torch.set_num_threads(3)
    return a3.PerceptionModel


def load(name,cat,root,device):
    cls=configure(root,device)
    info=None
    p=root/WEIGHT
    if name!="v14":
        p=directory(name)/WEIGHT
        info=read(p.parent/"manifest.json")
        check(p,cat["profiles"][name]["weight"])
    def create(path):
        return cls(str(path),device=device,score_threshold=.5,track_signal_board=True)
    if info is None or info["architecture"]==STD:
        obj=create(p)
    else:
        import torch
        from long_context import verify_and_install
        require(info["architecture"]==CTX,"Unsupported research model")
        state=torch.load(str(p),map_location="cpu",weights_only=True)
        require(state["architecture"]==CTX and state["input_contract"]==cat["contract"] and
                state["provenance"]["parent_sha256"]==cat["stock"] and state["provenance"]["arm"]==name,
                "Unexpected model metadata")
        obj=create(root/WEIGHT)
        verify_and_install(obj.model,state["model"])
    require(obj.track_signal_board and obj.score_threshold==.5 and not obj.lane_config.postprocess_enabled and
            obj.lane_config.prediction_threshold==.5,"Unexpected perception policy")
    return obj


def snapshot(result):
    payload=result.detections_payload()
    payload.pop("timings_ms",None)
    body=json.dumps(payload,sort_keys=True,allow_nan=False).encode()
    return dict(obstacle=sha(result.obstacle_mask),overlay=sha(result.object_overlay),
                objects=len(result.detections),payload=hashlib.sha256(body).hexdigest(),
                light=result.traffic_light_state,red=int(result.red_pixels_count))


def prime(net,name):
    # 使用即将订阅相机的同一个实例。原运行时无跟踪状态，样例只走内存，不进入 ROS。
    import cv2
    import numpy as np
    import torch
    details=read(ROOT/"samples/index.json")
    changes=[]
    with np.load(str(ROOT/"samples/masks.npz"),allow_pickle=False) as table:
        refs=table[name]
    for i in (0,1,2,3):
        info=details[i]
        bgr=cv2.imread(str(ROOT/"samples"/info["file"]))
        require(bgr is not None and sha(bgr)==info["sha"],"Damaged warmup input")
        pred=net.predict(bgr)
        if info.get("signal") is not None:
            require([pred.traffic_light_state,int(pred.red_pixels_count)]==info["signal"],
                    "Startup light or red pixel result changed")
        m=pred.lane_mask
        require(m.shape==(360,640) and m.dtype==np.uint8 and ((m==0)|(m==255)).all(),"Invalid startup mask")
        reference=np.unpackbits(refs[i]).reshape(360,640)>0
        changed=int(((m>0)!=reference).sum())
        require(changed<=max(12,round(.015*int(((m>0)|reference).sum()))),"Startup lane output changed")
        changes.append(changed)
    if str(net.device).startswith("cuda"):
        torch.cuda.synchronize()
    return changes


def smoke(name,device,repeats,cat,root):
    import cv2
    import numpy as np
    import torch
    samples=read(ROOT/"samples/index.json")
    inputs=[]
    for item in samples:
        im=cv2.imread(str(ROOT/"samples"/item["file"]))
        require(im is not None and im.shape==(360,640,3) and sha(im)==item["sha"],"Wrong sample")
        inputs.append(im)
    synchronize=torch.cuda.synchronize if device=="cuda" else lambda:None
    output=dict(profile=name,weight=cat["profiles"][name]["weight"],device=device,
                gpu=torch.cuda.get_device_name() if device=="cuda" else None,torch=str(torch.__version__),
                tf32=False,repeats=repeats,catalog=digest(ROOT/"catalog.json"),models={})
    baseline_rows=[]
    with np.load(str(ROOT/"samples/masks.npz"),allow_pickle=False) as archive:
        expected={k:archive[k] for k in ("v14",name)}
    for model in ("v14",name):
        net=load(model,cat,root,device)
        warmup=prime(net,model)
        stats=[]
        for i,im in enumerate(inputs):
            calls=[]
            hook=next(net.model.detector.backbone.body.children()).register_forward_hook(
                lambda mod,x,y:calls.append(True))
            try:
                result=net.predict(im)
            finally:
                hook.remove()
            require(len(calls)==1,"Expected one encoder pass")
            aux=snapshot(result)
            if model=="v14":
                baseline_rows.append(aux)
            else:
                require(baseline_rows[i]==aux,"Non-lane outputs differ from the stock model on sample "+str(i))
            if samples[i].get("signal") is not None:
                require([aux["light"],aux["red"]]==samples[i]["signal"],"Unexpected light/red return on sample "+str(i))
            mask=result.lane_mask
            require(mask.shape==im.shape[:2] and mask.dtype==np.uint8 and ((mask==0)|(mask==255)).all(),
                    "Unexpected mask geometry or type")
            ref=np.unpackbits(expected[model][i]).reshape(360,640)>0
            m=mask>0
            errors=int((ref!=m).sum())
            union=int((ref|m).sum())
            stats.append(dict(frame=i,differing_pixels=errors,union=union,**aux))
            require(errors<=max(12,round(.015*union)),"Mask drift on "+model+" sample "+str(i))
        timings=[]
        for i in range(3):
            net.predict(inputs[i%len(inputs)])
        synchronize()
        for i in range(repeats):
            t=time.perf_counter()
            net.predict(inputs[i%len(inputs)])
            synchronize()
            timings.append((time.perf_counter()-t)*1000)
        output["models"][model]=dict(rows=stats,milliseconds=timings,startup_changed_pixels=warmup,
            p50_p95_p99_ms=np.percentile(timings,[50,95,99]).tolist() if timings else [])
        del net
        gc.collect()
        if device=="cuda":
            torch.cuda.empty_cache()
    return output


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("name")
    cli.add_argument("--device",choices=["cuda","cpu"],default="cuda")
    cli.add_argument("--repeats",type=int,default=60)
    a=cli.parse_args()
    require(a.repeats>=0,"Negative repeat count")
    inventory=verify_kit(a.name)
    base=baseline(inventory,stock())
    print(json.dumps(smoke(a.name,a.device,a.repeats,inventory,base),allow_nan=False,indent=2))
