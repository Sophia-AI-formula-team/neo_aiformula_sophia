"""在 /home/workspace 旁边安装独立 Concept。禁止在原 workspace 内构建。"""
import argparse, contextlib, fcntl, hashlib, os, re, shutil, subprocess, sys, time, tarfile
from pathlib import Path
SRC=Path(__file__).resolve().parent
HOME=Path.home().resolve()
DATA=HOME/'concept-field'
PRIOR=('concept_v6275_ws','concept_1120_v6278_ws','concept_1121_ws','concept_field_fix_6276_ws')
RUNTIME=('aiformula_runtime/concept-drive-fix-20261119-1603','aiformula_runtime/concept-field-1635',
         'aiformula_runtime/concept-field-20261119','.local/share/concept-launcher')
REPOS=('src/neo-concept-1121','src/neo-concept-v6275','src/neo-concept-1120-v6278','neo-1121-concept-prep')
ORIGIN='Sophia-AI-formula-team/neo_aiformula_sophia'
BINS=('Concept','build.sh','field')
def digest(stream):
    h=hashlib.sha256()
    for chunk in iter(lambda:stream.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()

def sha(p):
    with p.open('rb') as f:return digest(f)

def require(value,message):
    if not value:raise ValueError(message)

def plain(path):
    require(path.is_absolute() and path.resolve()==path and not path.is_symlink(),'路径有链接或不规范 '+str(path))
    return path

def sibling(base,installed=False):
    base=plain(base)
    require(base.is_dir() and base.name=='workspace' and base.parent!=Path('/'),'请指定实际 /home/workspace 绝对路径')
    w=plain(base.with_name('conceptws'))
    require(re.fullmatch(r'[-./_a-zA-Z0-9]+',str(w)) and (installed or w!=SRC) and w not in SRC.parents,
            '部署源必须在目标工作区外，目标使用常规 Linux 路径')
    return w

def verify(source):
    files=[]
    for line in (source/'SHA256SUMS').read_text().splitlines():
        expected,entry=line.split('  ',1)
        p=plain(source/entry)
        require(source in p.parents and p.is_file() and sha(p)==expected,'包文件缺失或损坏 '+entry)
        files.append(entry)
    require(len(files)==len(set(files)) and all(s in files for s in (*BINS,'station.py','deploy.py','DEPLOY.md')),
            '部署清单不完整')
    return files

def check_old(path):
    plain(path)
    require(path.is_dir() and path!=HOME and path!=SRC and path not in SRC.parents,'拒绝清退此路径 '+str(path))
    for row in Path('/proc/self/mountinfo').read_text().splitlines():
        sub=Path(row.split()[4].replace(r'\040',' '))
        require(path!=sub and path not in sub.parents,'旧目录下有挂载 '+str(sub))
    if (path/'.git').exists():
        require((path/'.git').is_dir(),'保留旧 Git worktree，需先核对其所属仓库')
        def git(*args):
            return subprocess.check_output(['git','-C',str(path),*args],text=True).strip()
        url=git('remote','get-url','origin')
        require(url in ('https://github.com/'+ORIGIN+'.git','https://github.com/'+ORIGIN,'git@github.com:'+ORIGIN+'.git')
                and not git('status','--porcelain') and not (path/'.git/worktrees').exists(),
                '旧仓库存在独立工作或来源不符 '+str(path))
    else:
        known=(path/'activate_concept.bash').is_file() or (path/'install/share/concept_field').is_dir() or (
              (path/'src/concept_field/package.xml').is_file() and (path/'field').is_file()) or (
              (path/'install/concept').is_dir() and (path/'install/concept_control_gate').is_dir())
        if path==HOME/'.local/share/concept-launcher':
            known=bool({'field-install.sha256','check_overlay.py'} & {x.name for x in path.iterdir()})
        if path in [HOME/n for n in RUNTIME[:3]]:
            known=(path/'install').is_dir() and any(f.name=='concept' or f.name.startswith('concept_') for f in (path/'install').rglob('concept*'))
        require(known,'无法确认归属 '+str(path))

def legacy():
    targets=[]
    for n in (*PRIOR,*REPOS,*RUNTIME,*('concept-field/field-2.%s-1221'%i for i in range(5))):
        p=HOME/n
        if p.exists() or p.is_symlink():
            check_old(p)
            targets.append(p)
    return targets

def verify_models(directory):
    for line in (directory/'MODELS.sha256').read_text().splitlines():
        checksum,name=line.split('  ',1)
        model=plain(directory/name)
        require(directory in model.parents and sha(model)==checksum,'模型不符 '+name)

def migrate_venv(dest,old):
    if not old:return
    src=plain(old/'lib/python3.8/site-packages')
    require(src.is_dir() and sys.version_info[:2]==(3,8),'请核对旧 Python 3.8 环境')
    subprocess.run(['/usr/bin/python3','-m','venv','--without-pip','--system-site-packages',str(dest)],check=True)
    out=dest/'lib/python3.8/site-packages'
    shutil.copytree(src,out,symlinks=True,dirs_exist_ok=True)
    for f in out.rglob('*'):
        if f.is_symlink():
            resolved=f.resolve(strict=True)
            require(any(t in resolved.parents for t in (out,Path('/usr'),Path('/opt/ros/foxy'),Path('/home/dependencies'))),
                    '旧 Python 外部链接 '+str(f))
        elif f.suffix in ('.pth','.egg-link'):
            require(not any(x in f.read_text(errors='replace') for x in (*PRIOR,*REPOS)),'请先迁移 Python 路径 '+str(f))

def shortcuts(w):
    hidden=HOME/'.xdg-hidden/Desktop'
    desktop=hidden if hidden.is_dir() else HOME/'Desktop'
    if shutil.which('xdg-user-dir'):
        d=subprocess.check_output(['xdg-user-dir','DESKTOP'],text=True).strip()
        if d:desktop=Path(d)
    menu=HOME/'.local/share/applications'
    command=HOME/'.local/bin/concept-live'
    require(re.fullmatch(r'[-./_a-zA-Z0-9]+',str(command)),'请检查用户主目录')
    entries={command:('#!/bin/bash\nset -e\nunset NEO_SETUP\ncd "' + str(w) + '"\n'
                'if [[ $# == 1 && $1 == --verify-install ]];then exec bash tools/check.sh;fi\n'
                'if [[ $# == 1 && $1 == --desktop ]];then shift;fi\n'
                'mkdir -p "$HOME/concept-field/terminals"\n'
                'log="$HOME/concept-field/terminals/launcher.log"\n'
                'if ./Concept "$@" >> "$log" 2>&1; then exit 0; else rc=$?; fi\n'
                'if command -v zenity >/dev/null; then zenity --error --text="Concept 启动失败，详见 $log" || :;fi\n'
                'exit "$rc"\n').encode()}
    icon=('[Desktop Entry]\nType=Application\nName=Concept 2.19.1\nComment=Concept / LYA\nExec="'+str(command)+'"\n'
          'Icon=applications-engineering\nTerminal=false\nCategories=Science;\n').encode()
    for d in {menu,desktop,*[f for f in (HOME/'Desktop',hidden) if f.is_dir()]}:
        if d!=HOME:
            require(HOME in plain(d).parents,'无法确认桌面目录')
            entries[d/'Concept.desktop']=icon
    for p in entries:
        plain(p)
        if p.exists():
            require(p.is_file() and p.stat().st_size<65536,'检查入口文件 '+str(p))
            raw=p.read_bytes()
            owned=(raw==entries[p] or (p==command and any(tag in raw for tag in
                (b'concept_1121_ws',b'concept_v6275_ws',b'concept_1120_v6278_ws',b'/home/conceptws')))
                or (p!=command and b'Name=Concept' in raw and b'/.local/bin/concept-live' in raw))
            require(owned,'陌生快捷方式，请先核对 '+str(p))
    # 标准入口以外的旧快捷方式也清退。保留手改文件，需人工核对后才能继续。
    for d in (desktop,menu,HOME/'Desktop',HOME/'.xdg-hidden/Desktop',HOME/'.local/bin'):
        if d==HOME or not d.is_dir():continue
        for p in d.iterdir():
            if p.is_symlink() and p.resolve() in entries:raise ValueError('发现别名，先核对 '+str(p))
            if p in entries or not p.is_file() or (p.suffix!='.desktop' and 'concept' not in p.name.lower()):continue
            if p.stat().st_size>65536:continue
            buf=p.read_bytes()
            if not any(token in buf for token in (b'concept-live',b'concept_1121_ws',b'concept_1120_v6278_ws',b'concept_v6275_ws')):continue
            if not ('concept' in p.name.lower() and p.suffix=='.desktop' and b'Name=Concept' in buf):
                raise ValueError('请核对混用入口 '+str(p))
            entries[plain(p)]=None
    return entries

def archive_copy(items,destination,protected):
    # 只清退列出的精确路径。外部归档保存本地历史和录包，不能留在任一待删除目录。
    if not items:return
    require(destination is not None,'请指定 --archive 已有的外部实验记录目录')
    d=plain(destination)
    require(d.is_dir() and d!=HOME and HOME not in d.parents and os.access(d,os.W_OK) and all(p!=d and p not in d.parents for p in protected),'归档位置不可用')
    out=d/('old-concept-%d.tar'%time.time_ns())
    expected={}
    with tarfile.open(out,'x',dereference=False) as tar:
        for p in items:
            tag=p.as_posix().lstrip('/')
            for f in ([p] if not p.is_dir() else [p,*p.rglob('*')]):
                require(f.is_symlink() or f.is_dir() or f.is_file(),'发现特殊文件 '+str(f))
                if f.is_file() and not f.is_symlink():expected[f.as_posix().lstrip('/')]=sha(f)
            tar.add(p,arcname=tag)
    with out.open('rb') as f:os.fsync(f.fileno())
    with tarfile.open(out,'r') as tar:
        for key,checksum in expected.items():
            with tar.extractfile(key) as f:require(digest(f)==checksum,'归档不全 '+key)
            require(sha(Path('/')/key)==checksum,'归档时原文件发生变化 '+key)
    print('旧安装归档，仅供保管',out,flush=True)

def checked_install(w,software):
    verify(w)
    verify_models(w)
    subprocess.run(['bash','tools/check.sh']+(['--software'] if software else []),cwd=w,check=True)

def audit(w):
    require(not legacy(),'仍有旧安装')
    for path,b in shortcuts(w).items():
        require(b is not None and path.read_bytes()==b and os.access(path,os.X_OK),'入口核对失败 '+str(path))
        print('入口已核对',path,sha(path))
    subprocess.run([str(HOME/'.local/bin/concept-live'),'--verify-install'],check=True)

def retire(w,old,entries,archive):
    archive_copy(old+[p for p in entries if p.exists()],archive,[w,w.with_name('workspace'),*old])
    moved=[]
    before={p:(p.read_bytes(),p.stat().st_mode) if p.exists() else None for p in entries}
    try:
        for p in old:
            check_old(p)
            q=p.with_name('.retired-'+p.name+'-'+str(time.time_ns()))
            require(not q.exists() and not q.is_symlink(),'临时路径冲突')
            p.rename(q)
            moved.append((p,q))
        checked_install(w,False)
        for path,b in entries.items():
            path.parent.mkdir(parents=True,exist_ok=True)
            if b is None:path.unlink()
            else:
                path.write_bytes(b)
                path.chmod(0o755)
        audit(w)
    except BaseException:
        for p,q in reversed(moved):q.rename(p)
        for p,value in before.items():
            if value is None:
                if p.exists():p.unlink()
            else:
                p.write_bytes(value[0])
                p.chmod(value[1])
        raise
    for _,q in moved:
        require(q.name.startswith('.retired-') and plain(q).is_dir(),'临时目录发生变化')
        shutil.rmtree(q)

def idle():
    for cmd in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            parts=cmd.read_bytes().split(b'\0')
            if not parts:continue
            names=[Path(os.fsdecode(x)).name for x in parts[:4]]
            if any(n in ('concept-live','field_drive','field_panel','concept_control_gate','station.py','socket_can_sender_node_exe',
                          'motor_controller','concept_yolop_node','concept.launch.py','field.launch.py','concept_live') for n in names):
                raise ValueError('先停稳、解除驱动并关闭旧进程 '+cmd.parent.name)
        except (PermissionError,FileNotFoundError,ProcessLookupError):pass

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--base',type=Path,default=Path('/home/workspace'),help='默认原车 /home/workspace')
    ap.add_argument('--setup',type=Path)
    ap.add_argument('--archive',type=Path)
    ap.add_argument('action',choices=('plan','install','finish','software','audit'))
    a=ap.parse_args()
    os.umask(0o077)
    w=sibling(a.base,installed=a.action=='audit')
    if a.action in ('install','finish'):require(a.base==Path('/home/workspace') and w==Path('/home/conceptws'),'实装仅接受 /home/conceptws')
    files=verify(SRC)
    old=legacy()
    entries=shortcuts(w)
    setup=a.setup or a.base/'install/setup.bash'
    if a.action in ('install','finish'):require(setup==Path('/home/workspace/install/setup.bash'),'实装底层路径不符')
    require(setup and setup.is_absolute() and setup.is_file() and all(t not in setup.resolve().parents for t in [w,*old]),
            '请用 --setup 指定车上当前可用的 neo install/setup.bash')
    verify_models(SRC)
    print('目标',w,'底层',setup,'旧版本',old,'快捷方式',list(entries),flush=True)
    if a.action=='plan':
        if w.exists() and any(w.iterdir()):print('目标非空。先按 DEPLOY.md 核对、归档并移出旧实例。')
        return
    if a.action=='audit':
        require(w==Path('/home/conceptws') and a.base==Path('/home/workspace'),'仅核验实装路径')
        require((w/'.prepared2191').read_text().strip()==sha(w/'SHA256SUMS')==sha(SRC/'SHA256SUMS')
                and (w/'.field-underlay').read_text().strip()=='/home/workspace/install/setup.bash','版本或底层不一致')
        idle()
        audit(w)
        return
    if a.action in ('install','finish'):require(os.geteuid()!=0,'请使用实际桌面用户执行部署。')
    idle()
    for p in (w,a.base,DATA):
        require(all(p!=x and x not in p.parents and p not in x.parents for x in old if p!=DATA),'目录冲突')
    plain(DATA).mkdir(exist_ok=True)
    with contextlib.ExitStack() as stack:
        for key in ('station.lock','field.lock'):
            f=stack.enter_context(plain(DATA/key).open('a'))
            fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        os.environ['NEO_SETUP']=str(setup)
        if a.action=='finish':
            require(w.is_dir() and w.stat().st_uid==os.getuid(),'目标所有者不正确')
            require((w/'.prepared2191').read_text().strip()==sha(SRC/'SHA256SUMS')==sha(w/'SHA256SUMS')
                    and (w/'.field-underlay').read_text().strip()==str(setup),'请先在干净目录执行 install')
            checked_install(w,False)
            retire(w,old,entries,a.archive)
            print('切换成功。Concept 2.19.1 现为唯一入口。未启动车辆。')
            return
        if w.exists():
            require(w.is_dir() and w.stat().st_uid==os.getuid() and not any(w.iterdir()),'目标必须是当前用户拥有的全新空目录。保留已有工作，请先按 DEPLOY.md 核对。')
        else:w.mkdir()
        for name in files+['SHA256SUMS']:
            (w/name).parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(SRC/name,w/name)
        for b in BINS:(w/b).chmod(0o755)
        migrate_venv(w/'.venv',next((HOME/n/'venv' for n in ('concept_1121_ws','concept_1120_v6278_ws','concept_v6275_ws') if (HOME/n/'venv').is_dir()),None))
        subprocess.run(['bash','build.sh'],cwd=w,check=True)
        checked_install(w,a.action=='software')
        if a.action=='install':(w/'.prepared2191').write_text(sha(SRC/'SHA256SUMS'))
        print('构建检查通过，尚未清退旧版。' if a.action=='install' else '仅软件验证，拒绝 finish。')
if __name__=='__main__':
    try:main()
    except (OSError,ValueError,subprocess.CalledProcessError) as e:
        print('部署中断',e,file=sys.stderr)
        sys.exit(1)
