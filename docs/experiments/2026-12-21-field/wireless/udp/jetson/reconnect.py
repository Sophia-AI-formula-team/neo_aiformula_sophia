#!/usr/bin/python3
"""Interactive shortcut. No automatic activation on login or ROS restart."""
import os,sys,subprocess as sp,time,socket,secrets,fcntl,tempfile,json
from pathlib import Path
HERE=Path(__file__).resolve().parent
REMOTE=HERE==Path.home()/'.local/share/af-pad'
TITLE='AIFormula · 连接 UDP 手柄'
def dialog(kind,text):
    return sp.run(['zenity','--'+kind,'--title='+TITLE,'--width=420','--no-markup','--text='+text]).returncode

def service(unit):
    return sp.call(['systemctl','--user','is-active','--quiet',unit])==0

def probe():
    from link import CAR,PC,PORT,pack,unpack,blank
    token=secrets.token_bytes(16)
    start=time.monotonic()
    neutral=None
    last=seq=0
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind((CAR,PORT))
        sock.settimeout(.15)
        while time.monotonic()-start<4:
            try: data,addr=sock.recvfrom(512)
            except socket.timeout: continue
            if addr[0]!=PC:continue
            m=unpack(data)
            if not m or m[0]!=b'D':continue
            _,nonce,n,stamp,ok,*v=m
            if nonce!=token:
                sock.sendto(pack(b'C',token,n,stamp,0,*blank()),addr)
                continue
            if n<=seq: continue
            now=time.monotonic()
            if now-last>.1:neutral=None
            last,seq=now,n
            if not ok or v[8] or any(abs(v[i])>6000 for i in (0,1,3,4,6,7)) or max(v[2],v[5])>-30000:
                neutral=None
                continue
            if neutral is None:neutral=now
            if now-neutral>.75:return
    raise RuntimeError('未检测到持续回中的 DS4。检查电脑端发送服务、蓝牙和扳机。')

def car(check):
    lock=open(Path(os.environ['XDG_RUNTIME_DIR'])/'af-pad-connect.lock','w')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    if service('af-pad-ros'):
        return 'UDP 手柄接收已启动。'
    if service('af-pad') or service('af-isolated'):
        raise RuntimeError('车端测试接收服务占用端口。')
    if check:
        probe()
        return '已收到回中数据，未启动发布。'
    result=sp.run(['/usr/bin/python3',str(HERE/'switch.py'),'--live'],
                  capture_output=True,text=True,timeout=20)
    if result.returncode:
        raise RuntimeError(result.stderr.strip()[-360:] or 'UDP 接收未启动。')
    return result.stdout.strip()

def pc():
    pwd=sp.run(['zenity','--password','--title=Jetson · control@192.168.30.3'],capture_output=True)
    if pwd.returncode:sys.exit(0)
    if not service('af-pad'):
        sp.run(['systemctl','--user','start','af-pad'],check=True)
    for _ in range(25):
        try:
            d=json.loads((Path(os.environ['XDG_RUNTIME_DIR'])/'af-pad.json').read_text())
            if time.monotonic()-d['time']<.3 and d['local']:break
        except (OSError,ValueError,KeyError):pass
        time.sleep(.1)
    else:raise RuntimeError('本机未收到 DS4 数据。请检查蓝牙连接。')
    with tempfile.TemporaryFile() as f:
        f.write(pwd.stdout);f.seek(0)
        result=sp.run(['sshpass','-d',str(f.fileno()),'ssh','-T','-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=5','control@192.168.30.3','/usr/bin/python3 ~/.local/share/af-pad/reconnect.py --confirmed'],pass_fds=(f.fileno(),),capture_output=True,text=True,timeout=55)
    if result.returncode:raise RuntimeError(result.stdout.strip() or result.stderr.strip() or 'SSH 登录失败，请检查密码。')
    return result.stdout.strip()

if __name__=='__main__':
    cli=REMOTE and sys.argv[1:] in (['--confirmed'],['--check'])
    try:
        msg=car('--check' in sys.argv) if REMOTE else pc()
    except Exception as e:
        if cli:print(str(e))
        else:dialog('error',str(e))
        sys.exit(1)
    if cli:print(msg)
    else:dialog('info',msg)
