#!/usr/bin/env python3
"""1221 Jetson latency trial. Offline by default. Never starts a ROS node."""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time

CAT = "45a6bc41f54307fa82744a836772f039ebbde1e46790214191238ea693ec62b5"
MODEL = "threeway_37"
BASE = Path.home() / "aiformula_runtime"
OLD = BASE / "yolop-20261221"
STOCK = BASE / "yolop_a3_v14_20261012"
ENTRY = Path.home() / ".local/bin/yolop-launch"
MODES = ("half_nhwc", "half_nchw", "half_graph_nhwc", "half_graph_nchw")
ENGINE = '''"""Lane-only CUDA change. The trunk, RPN, RoI, signal and box paths stay in FP32."""
import torch
from torch import nn

class FastLane(nn.Module):
    def __init__(self, head, mode):
        super().__init__()
        self.head = head
        self.mode = mode
        self.layout = torch.channels_last if mode.endswith('nhwc') else torch.contiguous_format
        if mode.startswith('half'):
            self.head.half()
        self.head.to(memory_format=self.layout)
        self.eval()
        self.graph = None

    def forward(self, skips):
        if self.mode in ('half_graph_nhwc','half_graph_nchw'):
            if self.graph is None:
                self.inputs = [x.to(dtype=torch.float16, memory_format=self.layout) for x in skips]
                current = torch.cuda.current_stream()
                side = torch.cuda.Stream()
                side.wait_stream(current)
                with torch.cuda.stream(side):
                    for _ in range(4):
                        self.head(self.inputs)
                current.wait_stream(side)
                self.graph = torch.cuda.CUDAGraph()
                with torch.cuda.graph(self.graph, stream=side):
                    self.output = self.head(self.inputs).float().contiguous()
            if len(skips) != len(self.inputs):
                raise RuntimeError('Unexpected input count')
            for dest, x in zip(self.inputs, skips):
                if dest.shape != x.shape or x.dtype != torch.float32:
                    raise RuntimeError('Unexpected lane shape')
                dest.copy_(x)
            self.graph.replay()
            return self.output
        dtype = torch.float16 if self.mode.startswith('half') else torch.float32
        inputs = [x.to(dtype=dtype, memory_format=self.layout) for x in skips]
        if self.mode.startswith('amp'):
            with torch.cuda.amp.autocast(dtype=torch.float16, cache_enabled=False):
                result = self.head(inputs)
        else:
            result = self.head(inputs)
        return result.float().contiguous()

def accelerate(net, mode):
    if mode not in ('half_nhwc', 'half_nchw', 'amp_nhwc','fp32_nhwc','half_graph_nhwc','half_graph_nchw'):
        raise ValueError(mode)
    if net.training or next(net.parameters()).device.type != 'cuda':
        raise ValueError('Use the evaluated CUDA model')
    net.lane_head = FastLane(net.lane_head, mode)
'''


def need(condition, reason):
    if not condition:
        raise RuntimeError(str(reason))


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def validate(root):
    need(root.resolve(strict=True) == root, root)
    path = root / "catalog.json"
    need(not path.is_symlink() and sha(path) == CAT, "Expected original 1221 catalog")
    cat = json.loads(path.read_text(encoding="utf8"))
    for rel, digest in cat["files"].items():
        f = root / rel
        need(f.resolve(strict=True) == f and sha(f) == digest, rel)
    return cat


def once(s, a, b):
    need(s.count(a) == 1, "Unrecognized source version")
    return s.replace(a, b)


def build(root, stock, dst, mode):
    need(mode in MODES, mode)
    cat = validate(root)
    for rel in cat["files"]:
        f = dst / rel
        f.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(root / rel, f)
        if rel.endswith(("bin/python3", ".launch")):
            f.chmod(0o755)
    def put(rel, data):
        f = dst / rel
        f.write_bytes(data.encode("utf8"))
        cat["files"][rel] = sha(f)
    put("lane_fast.py", ENGINE)
    put("perception.py", once((root/"perception.py").read_text(encoding="utf8"), "    return obj\n",
        "    if name == 'threeway_37' and str(device).startswith('cuda'):\n"
        "        from lane_fast import accelerate\n"
        "        accelerate(obj.model, " + repr(mode) + ")\n"
        "    return obj\n"))
    put("yolop.launch", once((root/"yolop.launch").read_text(encoding="utf8"),
        'if [[ "$kit" == "$HOME/aiformula_runtime/yolop-20261221" && ',
        'if [[ ') .replace('Threeway 37 (short segment)', 'Threeway 37 '+mode+' (short segment)'))
    node = once((root/"vehicle_node.py").read_text(encoding="utf8"), "identity=dict(schema=",
        "identity=dict(lane_mode="+repr(mode)+",predict_ms=outcome.timings_ms['total'],schema=")
    node = once(node, "            self.identity.publish(",
        "            if self.received % 30 == 0:\n"
        "                self.get_logger().info('1221 ' + json.dumps(identity))\n"
        "            self.identity.publish(")
    put("vehicle_node.py", node)
    cat['bundle'] = 'field-20261221-' + mode
    (dst/"catalog.json").write_text(json.dumps(cat, indent=2, ensure_ascii=False)+"\n", encoding="utf8")
    for rel, h in cat["files"].items():
        need(sha(dst/rel) == h, rel)
    return cat


def run_model(root, stock, mode, repeats):
    import cv2
    import numpy as np
    import torch
    sys.path.insert(0, str(root))
    import field_contract as fc
    import perception as api
    sys.path.insert(0, str((stock / fc.SITE).parent))
    cat = fc.verify_kit(MODEL)
    fc.baseline(cat, stock)
    net = api.load(MODEL, cat, stock, 'cuda')
    images = [cv2.imread(str(root/'samples'/r['file'])) for r in fc.read(root/'samples/index.json')]
    if mode == 'trial':
        # The installed path only loads the selected lane mode, never a second model.
        api.prime(net, MODEL)
        return measure(net, images, api, torch, np, repeats)
    return net, images, api, torch, np


def measure(net, images, api, torch, np, repeats):
    api.prime(net, MODEL)
    refs = []
    for im in images:
        out = net.predict(im)
        refs.append((out.lane_mask > 0, api.snapshot(out)))
    torch.cuda.synchronize()
    ms = []
    for i in range(repeats):
        t = time.perf_counter()
        net.predict(images[i % len(images)])
        torch.cuda.synchronize()
        ms.append((time.perf_counter()-t)*1000)
    return dict(n=len(ms), p50=float(np.median(ms)), p95=float(np.percentile(ms,95)),
                refs=refs)


def compare(result, baseline, np):
    changes = []
    for (a, aux), (b, ref) in zip(result['refs'], baseline['refs']):
        need(aux == ref, 'Non-lane outputs changed')
        changes.append(int((a!=b).sum())/max(1,int((a|b).sum())))
    need(len(changes)==4 and max(changes)<=.015, 'Lane regression on startup images')
    return round(1-max(changes),6)


def eligible(row, base, limit):
    return (row['p95'] <= limit and row['p50'] <= .80*base['p50']
            and row['p95'] < base['p95'])


def show(mode, row, overlap):
    print('%s n=%s predict_ms P50=%.2f P95=%.2f minimum_IoU=%.5f' %
          (mode, row['n'], row['p50'], row['p95'], overlap), flush=True)


def benchmark(limit):
    net, images, api, torch, np = run_model(OLD, STOCK, 'original', 0)
    print('GPU', torch.cuda.get_device_name(), 'Torch', torch.__version__, flush=True)
    head = net.model.lane_head
    baseline = measure(net, images, api, torch, np, 20)
    show('original', baseline, 1.)
    from types import ModuleType
    engine = ModuleType('lane_fast')
    exec(compile(ENGINE, 'lane_fast.py', 'exec'), engine.__dict__)
    results = []
    for mode in MODES:
        try:
            net.model.lane_head = copy.deepcopy(head)
            engine.accelerate(net.model, mode)
            result = measure(net, images, api, torch, np, 20)
            overlap = compare(result, baseline, np)
            show(mode, result, overlap)
            if eligible(result, baseline, limit):
                results.append((result['p95'], mode))
        except Exception as exc:
            print(mode, 'rejected', str(exc)[:300], flush=True)
        finally:
            net.model.lane_head = head
    need(results, 'No mode passed. Original menu unchanged. Do not use for closed loop.')
    mode = min(results)[1]
    return mode, baseline, np


def redirect(target):
    need(target.is_file() and os.access(target, os.X_OK), target)
    with tempfile.TemporaryDirectory(dir=str(ENTRY.parent)) as folder:
        link = Path(folder)/'yolop-launch'
        link.symlink_to(target)
        os.replace(link, ENTRY)


def switch(mode, baseline, np, limit, apply):
    with tempfile.TemporaryDirectory(prefix='.1221-test-', dir=str(BASE)) as temp:
        dst = Path(temp)/'kit'
        build(OLD, STOCK, dst, mode)
        # Independent process to exercise the generated runtime and fresh GPU state.
        report = Path(temp)/'verify.json'
        subprocess.run([str(STOCK/'venv/bin/python3'), '-B', str(Path(__file__).resolve()),
                        '--verify-stage', str(dst), str(report)], check=True)
        info = json.loads(report.read_text(encoding="utf8"))
        info['refs'] = [(np.unpackbits(np.frombuffer(bytes.fromhex(bits),dtype=np.uint8)).reshape(360,640)>0, aux)
                        for bits,aux in info['refs']]
        show('retest '+mode, info, compare(info, baseline, np))
        need(eligible(info,baseline,limit), '60-frame retest failed. Original menu unchanged.')
        if not apply:
            print('Test only. No change to shortcuts.')
            return
        need(ENTRY.resolve(strict=True)==OLD/'yolop.launch', 'Menu changed during benchmark')
        final = BASE / ('yolop-1221-fast-'+sha(dst/'catalog.json')[:12])
        need(not final.is_symlink(), final)
        if final.exists():
            for f in dst.rglob('*'):
                if f.is_file():
                    installed = final/f.relative_to(dst)
                    need(installed.resolve(strict=True)==installed and sha(installed)==sha(f), installed)
        else:
            dst.rename(final)
        redirect(final/'yolop.launch')
        print('Activated', final, 'Run yolop --shadow first. No vehicle acceptance.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--apply',action='store_true')
    group.add_argument('--rollback',action='store_true')
    group.add_argument('--verify-stage',nargs=2,help=argparse.SUPPRESS)
    parser.add_argument('--p95-ms',type=float,default=100.)
    args = parser.parse_args()
    need(0 < args.p95_ms <= 100, 'Choose a positive P95 target up to 100 ms')
    if args.verify_stage:
        import numpy as np
        stage, out = map(Path, args.verify_stage)
        need(stage.parent.parent==BASE and stage.parent.name.startswith('.1221-test-') and
             stage.name=='kit' and out==stage.parent/'verify.json', 'Bad test path')
        r = run_model(stage, STOCK, 'trial', 60)
        r['refs'] = [(np.packbits(m).tobytes().hex(), aux) for m,aux in r['refs']]
        with out.open('x') as f:
            json.dump(r,f,allow_nan=False)
        return
    validate(OLD)
    need(ENTRY.is_symlink() and ENTRY.with_name('yolop').resolve(strict=True)==ENTRY.resolve(strict=True),
         'Unexpected selector links')
    if not args.rollback and os.environ.get('VN_FAST_REEXEC')!='1':
        os.environ.update(VN_FAST_REEXEC='1', PYTHONNOUSERSITE='1', PYTHONDONTWRITEBYTECODE='1',
                          LD_PRELOAD='/lib/aarch64-linux-gnu/libgomp.so.1')
        interpreter = str(STOCK/'venv/bin/python3')
        os.execv(interpreter, [interpreter,'-B',str(Path(__file__).resolve())]+sys.argv[1:])
    import fcntl
    with (BASE/'.yolop-install.lock').open('ab') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
        current = ENTRY.resolve(strict=True)
        if args.rollback:
            need(current==OLD/'yolop.launch' or (current.parent.parent==BASE and
                 current.parent.name.startswith('yolop-1221-fast-') and current.name=='yolop.launch'), current)
            redirect(OLD/'yolop.launch')
            print('Restored 1221 menu. Original latency applies.')
            return
        need(current==OLD/'yolop.launch', 'Stop YOLOP and roll back before another comparison.')
        mode, baseline, np = benchmark(args.p95_ms)
        import gc
        import torch
        gc.collect()
        torch.cuda.empty_cache()
        switch(mode, baseline, np, args.p95_ms, args.apply)


if __name__ == "__main__":
    main()
