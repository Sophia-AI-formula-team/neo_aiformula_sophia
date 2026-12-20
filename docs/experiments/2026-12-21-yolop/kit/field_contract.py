"""在导入 torch 和 ROS 之前核对文件与启动合同。Python 3.8+，仅标准库。"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import sys

ROOT=Path(__file__).resolve().parent
WEIGHT=Path("upstream/YOLOP_A3_Deploy/weights/shared_best.pth")
SITE=Path("venv/lib/python3.8/site-packages/yolop_a3_runtime")
CAMERA="/aiformula_sensing/zed_node/left_image/undistorted"
PREFIX="/aiformula_perception"
SCHEMA="vectornav-a3.v1"
STD="a3_mobilenet_shared_fpn_contract_v14"
CTX="a3_v14_lane_context_single_v1"
TOPICS=(
    ("pub_mask_image","/a3_shadow/lane_mask",PREFIX+"/road_detector/mask_image"),
    ("pub_annotated_mask_image","/a3_shadow/lane_overlay","/aiformula_visualization/road_detector/annotated_mask_image"),
    ("/cone_mask","/a3_shadow/obstacle_mask","/cone_mask"),
    ("/cone_bbox_image","/a3_shadow/object_overlay","/cone_bbox_image"),
    (PREFIX+"/yolop_a3/detections","/a3_shadow/detections",PREFIX+"/yolop_a3/detections"),
    ("/traffic_light/state","/a3_shadow/traffic_light_state",PREFIX+"/yolop_a3/traffic_light/state"),
    ("/red_pixels_count","/a3_shadow/red_pixels_count",PREFIX+"/yolop_a3/red_pixels_count"),
)


def require(value,message):
    if not value:
        raise RuntimeError(str(message))


def read(p):
    return json.loads(p.read_text(encoding="utf-8"))


def digest(p):
    h=hashlib.sha256()
    with p.open("rb") as stream:
        for buf in iter(lambda:stream.read(1024*1024),b""):
            h.update(buf)
    return h.hexdigest()


def check(p,expected):
    require(re.fullmatch("[0-9a-f]{64}",expected) and digest(p)==expected,"SHA-256 mismatch: "+str(p))


def stock():
    base=Path(os.environ.get("VN_STOCK",str(Path.home()/"aiformula_runtime/yolop_a3_v14_20261012")))
    require(base.is_absolute(),"Use an absolute location for the original installation")
    return base.resolve(strict=True)


def directory(name):
    require(re.fullmatch("[a-z0-9]+_[0-9]+",name),"Invalid profile ID")
    path=ROOT/"models"/name
    require(path.resolve(strict=True)==path,"Profile is redirected")
    return path


def verify_kit(selected=None):
    manifest=ROOT/"catalog.json"
    require(not manifest.is_symlink(),"Unexpected catalog link")
    cat=read(manifest)
    require(cat["schema"]==SCHEMA,"Incorrect kit version")
    if selected:
        require(selected in cat["profiles"],"Unknown model ID: "+selected)
    files=cat["files"]
    for rel,h in files.items():
        path=ROOT/rel
        require(not Path(rel).is_absolute() and ".." not in Path(rel).parts and path.resolve(strict=True)==path,rel)
        if not selected or not rel.startswith("models/") or rel.startswith("models/"+selected+"/"):
            check(path,h)
    require({"field_contract.py","perception.py","vehicle_node.py","yolop.launch","long_context.py"}<=set(files),
            "Missing binding files")
    for name in ([selected] if selected else list(cat["profiles"])):
        f=directory(name)/WEIGHT
        info=read(f.parent/"manifest.json")
        item=cat["profiles"][name]
        require(info["id"]==name and info["stock_sha256"]==cat["stock"] and info["sha256"]==item["weight"],
                "Payload and manifest do not match")
        require(files[f.relative_to(ROOT).as_posix()]==item["weight"] and f.stat().st_size==info["bytes"],"Payload size")
        require(info["input_contract"]==cat["contract"] and info["frozen_tensors"]==292 and
                info["frozen_digest"]==cat["frozen_digest"],"Different A3 contract")
        require({STD:36,CTX:49}.get(info["architecture"])==info["lane_tensors"],"Architecture mismatch")
        if info["architecture"]==CTX:
            require(files["long_context.py"]==info["module"] and info["new_params"]==20032,"Context implementation changed")
        for binding in ("run_a3.py","venv/bin/python3"):
            require(("models/"+name+"/"+binding) in files,"Missing isolated entry point")
    return cat


def baseline(cat,root):
    check(root/WEIGHT,cat["stock"])
    for filename,expected in cat["runtime"].items():
        check(root/SITE/filename,expected)
    return root


def installation(cat,root,launcher):
    require((root/"venv/bin/python3").is_file(),"A3 venv is missing")
    check(Path(launcher),cat["launcher"])
    baseline(cat,root)

def arguments(name,mode):
    require(mode in ("shadow","vehicle"),"Expected shadow or vehicle")
    remapping=1 if mode=="shadow" else 2
    out=["--ros-args","-r","__ns:="+PREFIX]
    for key,value in (("weights",str(directory(name)/WEIGHT)),("device","cuda"),("score_threshold","0.5"),
                      ("use_sim_time","false"),("input_image_topic",CAMERA)):
        out.extend(["-p",key+":="+value])
    for entry in TOPICS:
        out.extend(["-r",entry[0]+":="+entry[remapping]])
    return out


def validate_process(name,argv):
    mode=os.environ.get("VN_MODE")
    require(name==os.environ.get("VN_PROFILE"),"Unexpected profile")
    require(mode=="shadow" or (mode=="vehicle" and os.environ.get("VN_APPROVED")=="FIELD_TEAM_READY"),
            "Unconfirmed topic mode")
    cat=verify_kit(name)
    require(mode=="shadow" or cat["profiles"][name]["vehicle_topics"],"This model is offline/shadow only")
    require(os.environ.get("VN_CATALOG")==digest(ROOT/"catalog.json"),"Kit changed between checks")
    expected=arguments(name,mode)
    require(list(argv)==expected,"Unexpected ROS arguments. Check the frozen launcher, mode, device and parameters")
    baseline(cat,stock())
    return cat,mode


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("action",nargs="?",choices=["stock","verify","prepare","catalog","command"],default="verify")
    parser.add_argument("--model")
    parser.add_argument("--mode",choices=["shadow","vehicle"],default="shadow")
    parser.add_argument("--launcher",type=Path)
    args=parser.parse_args()
    if args.action=="stock":
        cat=read(ROOT/"catalog.json")
        installation(cat,stock(),args.launcher)
        print("A3 V14",cat["stock"])
        return
    cat=verify_kit(args.model)
    if args.action=="prepare":
        require(args.model and args.launcher,"Expected --model and --launcher")
        require(args.mode=="shadow" or cat["profiles"][args.model]["vehicle_topics"],"Model restricted to offline/shadow")
        installation(cat,stock(),args.launcher)
        (directory(args.model)/"venv/bin/python3").chmod(0o755)
        print("A3 installed weights, launcher and runtime verified")
    elif args.action=="catalog":
        print(digest(ROOT/"catalog.json"))
    elif args.action=="command":
        require(args.model,"Expected --model")
        print(json.dumps(arguments(args.model,args.mode)))
    else:
        print("Kit",cat["schema"],digest(ROOT/"catalog.json"))
        for name,row in cat["profiles"].items():
            print(name,row["weight"],row["role"])
        print("Local file check only. No ROS or vehicle acceptance.")


if __name__=="__main__":
    main()
