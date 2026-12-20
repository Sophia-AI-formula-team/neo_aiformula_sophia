"""Read completed Foxy SQLite recordings without a ROS installation. No playback or publication."""
import argparse
from collections import Counter,defaultdict
from contextlib import closing
import json
import math
from pathlib import Path
import sqlite3
import struct

CAMERA="/aiformula_sensing/zed_node/left_image/undistorted"
DET="/aiformula_perception/yolop_a3/detections"
SHADOW="/a3_shadow/detections"
CLOUD="/aiformula_perception/lane_line_publisher/lane_lines/"
FLAG="/point_flag"
GATE="/aiformula_control/motor_controller/gate_status"
ASSIST="/semantic_drive/map_assist_045/status"
META=("/vectornav/experiment","/a3_shadow/experiment")
MASK=("/aiformula_perception/road_detector/mask_image","/a3_shadow/lane_mask")
ORDER=(.5,.95,.99,1.)
WANT={**{k:"std_msgs/msg/String" for k in (DET,SHADOW,GATE,ASSIST,*META)},
      **{k:"sensor_msgs/msg/Image" for k in (CAMERA,*MASK)},FLAG:"std_msgs/msg/Bool",
      **{CLOUD+k:"sensor_msgs/msg/PointCloud2" for k in ("left","right","center")}}


def quant(a):
    if not a:
        return []
    s=sorted(a)
    def value(p):
        i=p*(len(s)-1)
        lo=int(i)
        return round(float(s[lo]+(i-lo)*(s[math.ceil(i)]-s[lo])),3)
    return [value(q) for q in ORDER]


def nsec(sec,ns):
    if not isinstance(sec,int) or not isinstance(ns,int) or not 0<=ns<1000000000:
        raise ValueError("Invalid source stamp")
    return sec*1000000000+ns


def parse(blob,kind):
    if len(blob)<5 or blob[:2]!=b"\x00\x01":
        raise ValueError("Only little-endian CDR v1 from the field bags is supported")
    if kind=="std_msgs/msg/String":
        n=struct.unpack_from("<I",blob,4)[0]
        if n<1 or len(blob)<8+n or blob[7+n]!=0:
            raise ValueError("Incomplete CDR string")
        obj=json.loads(blob[8:7+n].decode("utf8"))
        if not isinstance(obj,dict):
            raise ValueError("Expected JSON object")
        return obj
    if kind=="std_msgs/msg/Bool":
        if blob[4]>1:
            raise ValueError("Malformed Bool")
        return bool(blob[4])
    sec,ns,size=struct.unpack_from("<iII",blob,4)
    if size<1 or 16+size>len(blob) or blob[15+size]!=0:
        raise ValueError("Missing or oversized frame id")
    h,w=struct.unpack_from("<II",blob,(16+size+3)&~3)
    return nsec(sec,ns),w,h


def read(db):
    path=db.resolve(strict=True)
    if path.suffix!=".db3" or not path.is_file():
        raise ValueError("Pass completed rosbag2 SQLite files")
    for ending in ("-wal","-journal"):
        aux=Path(str(path)+ending)
        if aux.is_file() and aux.stat().st_size:
            raise ValueError("Active or uncommitted recording, check a finalized copy first")
    with closing(sqlite3.connect(path.as_uri()+"?mode=ro&immutable=1",uri=True)) as conn:
        conn.execute("pragma query_only=on")
        names={}
        for id_,name,ty,form in conn.execute("select id,name,type,serialization_format from topics"):
            if name not in WANT:
                continue
            if ty!=WANT[name] or form!="cdr":
                raise ValueError((name,ty,form))
            names[id_]=name
        if not names:
            raise ValueError("No known perception, camera or trajectory topics")
        small=[i for i,name in names.items() if WANT[name].startswith("sensor_msgs")]
        marks=lambda xs:",".join(["?"]*len(xs))
        data="data" if not small else "case when topic_id in ("+marks(small)+") then substr(data,1,256) else data end"
        q="select timestamp,topic_id,"+data+" from messages where topic_id in ("+marks(names)+") order by timestamp,id"
        for stamp,k,blob in conn.execute(q,small+list(names)):
            name=names[k]
            try:
                yield stamp,name,parse(blob,WANT[name])
            except (ValueError,KeyError,struct.error) as e:
                raise ValueError((db.name,name,stamp,str(e))) from e


def summarize(events,files):
    recv=defaultdict(list)
    stamps=defaultdict(list)
    dimensions=defaultdict(Counter)
    counts=defaultdict(list)
    lights=Counter()
    timings=[]
    payload_types=Counter()
    manual=[]
    valid=[]
    reasons=Counter()
    phases=Counter()
    commands=0
    profiles=defaultdict(list)
    for t,k,v in events:
        recv[k].append(t)
        if k in (DET,SHADOW):
            if "header" in v:
                p=v["header"]["stamp"]
                stamps[k].append((t,nsec(p["sec"],p["nanosec"])))
            ms=v.get("timings_ms",{}).get("total")
            if isinstance(ms,(int,float)) and math.isfinite(ms):
                timings.append(ms)
            lights[str(v.get("traffic_light_state","missing"))]+=1
            payload_types[str(v.get("temporal_status","absent"))]+=1
        elif k in META:
            src=nsec(v["sec"],v["nanosec"])
            stamps[k].append((t,src))
            m=(v["profile"],v["sha256"],v["run"],v["mode"])
            profiles[m].append((v["sequence"],src,v["callback_ms"]))
        elif k==FLAG:
            valid.append((t,v))
        elif k==GATE:
            reasons[str(v.get("reason","missing"))]+=1
            if type(v.get("manual_held")) is bool:
                manual.append((t,v["manual_held"]))
            commands+=int(v.get("reason")=="semantic_go")
        elif k==ASSIST:
            phases[str(v.get("phase","missing"))]+=1
        else:
            source,w,h=v
            stamps[k].append((t,source))
            if k.startswith(CLOUD):
                counts[k].append((t,source,w*h))
            else:
                dimensions[k][str(w)+"x"+str(h)]+=1

    def runs(seq,target):
        prev=None
        start=None
        groups=[]
        for t,x in seq:
            if start is not None and (t-prev>200000000 or t<=prev or x!=target):
                groups.append((prev-start)/1e6)
                start=None
            if x==target and start is None:
                start=t
            prev=t
        if start is not None:
            groups.append((prev-start)/1e6)
        return dict(samples=sum(x==target for t,x in seq),runs=len(groups),longest_observed_ms=round(max(groups,default=0),3))

    topic_stats={}
    for k,ts in recv.items():
        stat=dict(n=len(ts),span_s=round((ts[-1]-ts[0])/1e9,3))
        if k in stamps:
            values=stamps[k]
            src=[s for _,s in values]
            dt=[b-a for a,b in zip(src,src[1:])]
            delays=[(t-s)/1e6 for t,s in values if s>0]
            stat.update(stamped=len(src),unique=len(set(src)),zero=src.count(0),
                repeated=len(src)-len(set(src)),negative_steps=sum(d<0 for d in dt),
                interval_ms=quant([d/1e6 for d in dt if d>0]),gaps_over_200ms=sum(d>200000000 for d in dt),
                arrival_minus_header_ms=quant(delays),negative_delays=sum(d<0 for d in delays))
        if k in dimensions:
            stat.update(shapes=dimensions[k])
        if k in counts:
            ns=[n for _,_,n in counts[k]]
            stat.update(empty=ns.count(0),at_least_3=sum(n>=3 for n in ns),point_counts=quant(ns))
        topic_stats[k]=stat
    links={}
    srcsets={k:{v for t,v in stream if v>0} for k,stream in stamps.items()}
    for k,observed in srcsets.items():
        if k==CAMERA:
            continue
        links[k]=dict(stamps=len(observed),exact_camera=len(observed&srcsets[CAMERA]) if CAMERA in srcsets else None)
    left,right,center=[CLOUD+k for k in ("left","right","center")]
    lane_counts={}
    if left in counts and right in counts:
        def unique(q):
            pos=Counter(s for t,s,w in counts[q])
            return {s:n for t,s,n in counts[q] if s>0 and pos[s]==1}
        a,b=unique(left),unique(right)
        ids=set(a)&set(b)
        lane_counts=dict(left_right_unique=len(ids),both_empty=sum(a[s]==b[s]==0 for s in ids),
              either_ge3=sum(max(a[s],b[s])>=3 for s in ids),both_ge3=sum(min(a[s],b[s])>=3 for s in ids))
        if center in counts:
            c=unique(center)
            lane_counts.update(triples=len(ids&set(c)),center_ge3=sum(c[s]>=3 for s in ids&set(c)))
    tags=[]
    for (name,weight,run,mode),seq in profiles.items():
        ids=[j for j,s,ms in seq]
        sources={s for j,s,ms in seq if s>0}
        key=SHADOW if mode=="shadow" else DET
        tags.append(dict(profile=name,weight=weight,run=run,mode=mode,n=len(seq),
              missing_sequences=max(ids)-min(ids)+1-len(set(ids)),sequence_duplicates=len(ids)-len(set(ids)),
              exact_detections=len(sources&srcsets.get(key,set())),callback_ms=quant([m for j,s,m in seq])))
    warnings=[]
    if not profiles:
        warnings.append("No experiment ID. Never infer the model from the detections topic.")
    if len(profiles)>1:
        warnings.append("Multiple tagged sessions. Split before comparing models.")
    if len({DET,SHADOW}&set(recv))>1:
        warnings.append("Both output namespaces recorded. Combined timings cannot be attributed to one model.")
    if CAMERA not in stamps:
        warnings.append("Missing original camera frames. No same-frame counterfactual replay.")
    if DET not in recv and SHADOW not in recv:
        warnings.append("Detections not recorded.")
    if any(q.get("negative_delays") for q in topic_stats.values()):
        warnings.append("Negative arrival-minus-header intervals. Check clock domains.")
    return dict(files=files,quantile_order=ORDER,topics=topic_stats,exact_stamp_links=links,models=tags,
                model_total_ms=quant(timings),model_total_n=len(timings),light_samples=lights,
                temporal_status=payload_types,lane_counts=lane_counts,point_flag_false=runs(valid,False) if valid else None,
                manual_held=runs(manual,True) if manual else None,gate_reason_samples=reasons,semantic_go_samples=commands,
                mapassist_phase_samples=phases,warnings=warnings)


def analyze(paths):
    last=None
    ordered=[]
    for p in paths:
        if p.is_dir():
            parts=list(p.glob("*.db3"))
            if not parts:
                raise ValueError("No SQLite files in "+str(p))
            def first_stamp(path):
                with closing(sqlite3.connect(path.resolve().as_uri()+"?mode=ro&immutable=1",uri=True)) as c:
                    return c.execute("select min(timestamp) from messages").fetchone()[0] or 0
            ordered.extend(sorted(parts,key=first_stamp))
        else:
            ordered.append(p)
    if len(set(p.resolve() for p in ordered))!=len(ordered):
        raise ValueError("Duplicate input DB")
    def records():
        nonlocal last
        for p in ordered:
            for t,k,v in read(p):
                if last is not None and t<last:
                    raise ValueError("Pass time-ordered parts of one recording")
                last=t
                yield t,k,v
    return summarize(records(),[p.name for p in ordered])


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("recording",type=Path,nargs="+")
    parser.add_argument("--out",type=Path)
    args=parser.parse_args()
    doc=json.dumps(analyze(args.recording),indent=2,allow_nan=False,ensure_ascii=False)
    if args.out:
        with args.out.open("x",encoding="utf8") as f:
            f.write(doc+"\n")
    else:
        print(doc)
