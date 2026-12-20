"""Jetson / Foxy 1121 → 1221. Stop perception before switching."""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from contextlib import ExitStack

SOURCE = Path(__file__).resolve().parent / "kit"
CATALOG = "45a6bc41f54307fa82744a836772f039ebbde1e46790214191238ea693ec62b5"
LEGACY = "95d86ec1885751c47165db38ed8abaa4fe83e33f6ee68ec6d1d7bae1942a14a4"
OLD_DESKTOP = "dc94348e953d385ae416c99f2ee55ad84e06fdbe07086a8c7d8034157132008d"
WEIGHT = "models/threeway_37/upstream/YOLOP_A3_Deploy/weights/shared_best.pth"


def need(ok, what):
    if not ok:
        raise RuntimeError(str(what))


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def plain(path):
    need(path.is_absolute() and path.resolve() == path and not path.is_symlink(), path)
    return path


def lock(stack, path):
    stream = stack.enter_context(plain(path).open("ab"))
    fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)


def remove_tree(path, parent):
    need(plain(path).parent == plain(parent) and path.is_dir(), path)
    need(not os.path.ismount(path) and shutil.rmtree.avoids_symlink_attacks, path)
    shutil.rmtree(path)


def deploy(weight, launch, desktop):
    home = plain(Path.home())
    need(home == Path("/home/control") and desktop.is_dir() and home in plain(desktop).parents, desktop)
    rt = plain(home / "aiformula_runtime")
    stock = plain(rt / "yolop_a3_v14_20261012")
    old = plain(rt / "2026-11-19-yolop-selection")
    dst = plain(rt / "yolop-20261221")
    entry = home / ".local/bin/yolop-launch"
    alias = entry.with_name("yolop")
    icons = [desktop / "YOLOP.desktop", home / ".local/share/applications/aiformula-yolop.desktop"]
    need(sha(SOURCE / "catalog.json") == CATALOG, "Unexpected release catalog")
    cat = json.loads((SOURCE / "catalog.json").read_text())
    need(sha(weight) == cat["files"][WEIGHT], "Wrong Threeway weights")
    need(sha(launch / "yolop_a3.launch.py") == cat["launcher"], "Unexpected live launcher")
    for filename in ("allnodes.launch.py", "allnodes_2.launch.py"):
        f = launch / filename
        if not f.exists() and filename == "allnodes_2.launch.py":
            continue
        defaults = re.findall(r"""DeclareLaunchArgument\(\s*['"]launch_yolop_a3['"]\s*,\s*default_value\s*=\s*['"](\w+)['"]""", f.read_text())
        need(defaults == ["false"], "Check 1119 launch_yolop_a3 default in " + str(f))
    for path in [entry, alias] + icons:
        plain(path.parent).mkdir(exist_ok=True, parents=True)
    with ExitStack() as stack:
        lock(stack, rt / ".yolop-install.lock")
        retire = (old / "yolop.launch").exists()
        if old.exists() and not retire:
            need(not any((old / part).exists() for part in ("bundles", "foxy-env", "source", "archives")), old)
        if retire:
            need(sha(plain(old / "yolop.launch")) == LEGACY, "Unrecognized November launcher")
            for f in old.glob("selector-*.lock"):
                lock(stack, f)
        if dst.exists():
            need(sha(plain(dst / "catalog.json")) == CATALOG, "Unexpected target directory")
            need(all(not p.is_symlink() and (p.is_dir() or p.relative_to(dst).as_posix() in cat["files"]
                     or p == dst / "catalog.json") for p in dst.rglob("*")), "Unexpected local files in target")
        for f in [entry, alias]:
            if f.is_symlink():
                need(f.resolve() in (old / "yolop.launch", dst / "yolop.launch", entry), f)
            else:
                need(not f.exists() or sha(f) in (LEGACY, cat["files"]["yolop.launch"]), f)
        for f in icons:
            if f.exists() or f.is_symlink():
                need(sha(f) in (OLD_DESKTOP, cat["files"]["YOLOP.desktop"]), f)
        with tempfile.TemporaryDirectory(prefix=".switch-", dir=str(rt)) as scratch:
            tmp = Path(scratch)
            new = tmp / "kit"
            for rel, digest in dict(cat["files"], **{"catalog.json": CATALOG}).items():
                target = new / rel
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(weight if rel == WEIGHT else SOURCE / rel, target)
                need(sha(target) == digest, rel)
            for rel in ("yolop.launch", "models/threeway_37/venv/bin/python3"):
                (new / rel).chmod(0o755)
            subprocess.run([sys.executable, "-B", "field_contract.py", "verify"], cwd=new, check=True)
            # 在切换前，用待装的程序和车机解释器顺序核对两款模型，不订阅或发布 ROS 消息。
            subprocess.run(["bash", "yolop.launch", "--warmup"], cwd=new, check=True)
            undo = []
            try:
                if dst.exists():
                    dst.rename(tmp / "previous")
                    undo.append(lambda: (tmp / "previous").rename(dst))
                new.rename(dst)
                undo.append(lambda: dst.rename(new))
                for path, link in [(entry, dst / "yolop.launch"), (alias, Path("yolop-launch"))] + [(i, None) for i in icons]:
                    temp = path.with_name("." + path.name + ".1221")
                    need(not temp.exists() and not temp.is_symlink(), temp)
                    if link:
                        temp.symlink_to(link)
                    else:
                        shutil.copyfile(dst / "YOLOP.desktop", temp)
                        temp.chmod(0o755)
                    saved = path.with_name(temp.name + ".prev")
                    need(not saved.exists() and not saved.is_symlink(), saved)
                    if path.exists() or path.is_symlink():
                        path.rename(saved)
                        undo.append(lambda s=saved, p=path: os.replace(s, p))
                    else:
                        undo.append(lambda p=path: p.unlink(missing_ok=True))
                    temp.rename(path)
                need(alias.resolve(strict=True) == entry.resolve(strict=True) == dst / "yolop.launch", entry)
                need(all(sha(i) == cat["files"]["YOLOP.desktop"] for i in icons), "Desktop mismatch")
                subprocess.run([str(alias), "--check"], check=True)
            except BaseException:
                for rollback in reversed(undo):
                    rollback()
                raise
            for path in [entry, alias] + icons:
                path.with_name("." + path.name + ".1221.prev").unlink(missing_ok=True)
        # 只删已经识别的旧启动程序和专用依赖。旧现场日志、实验报告、原车 A3 和其他节点保留。
        if retire:
            for name in ("bundles", "foxy-env", "source", "archives", "before-live", "before-a4light-live"):
                target = plain(old / name)
                if target.exists():
                    remove_tree(target, old)
            for path in [old / "YOLOP.desktop", old / "yolop.launch", *old.glob("selector-*.lock")]:
                plain(path).unlink(missing_ok=True)
            if not any(old.iterdir()):
                old.rmdir()
            else:
                print("Preserved November records:", old)
        need(not (old / "yolop.launch").exists() and not (old / "bundles").exists(), old)
        print("Installed", dst, "A3 base", stock)


if __name__ == "__main__":
    deploy(*(Path(arg) for arg in sys.argv[1:]))
