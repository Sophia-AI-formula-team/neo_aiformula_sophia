"""DS4 authenticated transport. The optional receiver callback handles ROS."""
import collections, hashlib, hmac, os, secrets, socket, struct, sys, time
from pathlib import Path

PC, CAR = '192.168.30.2', '192.168.30.3'
PORT = 39304
CLOCK = time.monotonic
PAD = '10:18:49:a1:89:62'
KEY = (Path.home()/'.config/af-pad/secret').read_bytes()
assert len(KEY)==32
FRAME = struct.Struct('!c16sQQB8hH')
STAT = Path(os.environ['XDG_RUNTIME_DIR'])/'af-pad.json'

def pack(kind, *args):
    raw = FRAME.pack(kind, *args)
    return raw + hmac.digest(KEY, raw, 'sha256')

def unpack(raw):
    if len(raw)==FRAME.size+32 and hmac.compare_digest(raw[-32:], hmac.digest(KEY,raw[:-32],'sha256')):
        return FRAME.unpack(raw[:-32])

def blank():
    return [0]*9

def receiver(bridge=None):
    s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    s.bind((CAR,PORT))
    s.settimeout(.008)
    token=secrets.token_bytes(16)
    issued=CLOCK()
    prior=None
    prior_at=0.
    last=seq=count=0
    state='WAIT'
    while True:
        try: data,addr=s.recvfrom(512)
        except socket.timeout: data=None
        now=CLOCK()
        if bridge: bridge.tick(now)
        if last and now-last>.10:
            print('TIMEOUT: input cleared gap_ms=%.1f seq=%d'%((now-last)*1000,seq),flush=True)
            token=secrets.token_bytes(16)
            prior=None
            issued=now
            last=seq=0
            state='WAIT'
        if not data or addr[0]!=PC: continue
        msg=unpack(data)
        if not msg or msg[0]!=b'D': continue
        _,nonce,n,stamp,connected,*values=msg
        # Renew before expiry. A lost challenge does not invalidate the
        # previous grant early. Each grant retains its own 75 ms lifetime.
        if now-issued>=.045:
            prior,prior_at=token,issued
            token,issued=secrets.token_bytes(16),now
        if nonce!=token:
            s.sendto(pack(b'C',token,n,stamp,0,*blank()),addr)
            if nonce!=prior or now-prior_at>.075:continue
        if n<=seq or connected not in (0,1) or values[8]>8191: continue
        seq,last=n,now
        count+=1
        label='PAD' if connected else 'NO_PAD'
        if label!=state or count%1000==0:
            print(label,'received',count,'seq',seq,flush=True)
        state=label
        kind=bridge.accept(now,values if connected else None) if bridge else b'A'
        if nonce==token:
            s.sendto(pack(kind,token,n,stamp,connected,*(values if connected else blank())),addr)

def find_pad():
    for d in Path('/sys/class/input').glob('js*'):
        try:
            if (d/'device/uniq').read_text().strip().lower()!=PAD: continue
            import fcntl
            for hid in Path('/sys/class/hidraw').glob('hidraw*'):
                if ('hid_uniq='+PAD) not in (hid/'device/uevent').read_text().lower().splitlines(): continue
                with open('/dev/input/'+d.name,'rb',buffering=0) as js:
                    axes=fcntl.ioctl(js,0x80406a32,bytes(64))
                    keys=fcntl.ioctl(js,0x84006a34,bytes(1024))
                    if axes[:8]!=bytes([0,1,2,3,4,5,16,17]) or struct.unpack('13H',keys[:26])!=(304,305,307,308,310,311,312,313,314,315,316,317,318): continue
                    raw=os.open('/dev/'+hid.name,os.O_RDONLY|os.O_NONBLOCK)
                    os.set_blocking(js.fileno(),False)
                    return os.dup(js.fileno()),raw
        except OSError: pass

def sender():
    import json,select
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sock.bind((PC,0))
    sock.connect((CAR,PORT))
    sock.setblocking(False)
    token=bytes(16)
    seq=secrets.randbits(48)
    fd=None
    mode='offline'
    fresh=0
    a=blank()
    replies=collections.deque(maxlen=500)
    pending={}
    due=report=scan=last=latest=0
    ack=lost=sent=0
    echo=None
    while True:
        now=CLOCK()
        if fd is None and now>=scan:
            pair=find_pad()
            if pair:
                fd,raw=pair
                fresh=0
                initialized=set()
            scan=now+.5
            a=blank()
        if fd is not None:
            try:
                while select.select([raw],[],[],0)[0]:
                    packet=os.read(raw,256)
                    if not packet: raise OSError()
                    if (packet[0],len(packet)) in ((17,78),(1,64)): fresh=CLOCK()
                while True:
                    buf=os.read(fd,2048)
                    if not buf: raise OSError()
                    for _,v,typ,i in struct.iter_unpack('IhBB',buf):
                        if typ&128: initialized.add((typ,i))
                        if typ&2 and i<8: a[i]=v
                        if typ&1 and i<13: a[8]=(a[8]&~(1<<i))|(int(bool(v))<<i)
            except BlockingIOError: pass
            except OSError:
                os.close(raw)
                os.close(fd)
                fd=None
                a=blank()
        good=fd is not None and CLOCK()-fresh<.10 and len(initialized)>=21
        if now>=due:
            seq+=1
            stamp=time.monotonic_ns()
            pending[seq]=now
            sent+=1
            try: sock.send(pack(b'D',token,seq,stamp,int(good),*(a if good else blank())))
            except OSError: pass
            due=max(now+.001,due+.01) if due and now-due<.01 else now+.01
        if select.select([sock],[],[],max(0,due-CLOCK()))[0]:
            try: msg=unpack(sock.recv(512))
            except OSError: msg=None
            if msg and msg[2] in pending:
                kind,nonce,n,stamp,connected,*values=msg
                age=(time.monotonic_ns()-stamp)/1e6
                if age<150 and kind in (b'A',b'C',b'W',b'L',b'T'):
                    pending.pop(n)
                    if kind==b'C':
                        sent-=1
                        if n>latest: token=nonce
                        due=CLOCK()
                    elif nonce==token:
                        ack+=1
                        replies.append(age)
                        if n>latest:
                            mode={b'A':'monitor',b'W':'waiting',b'L':'live',b'T':'test'}[kind]
                            latest,last=n,CLOCK()
                            echo=values if connected else None
        now=CLOCK()
        while pending and now-next(iter(pending.values()))>.15:
            pending.pop(next(iter(pending)))
            lost+=1
        if now>=report:
            report=now+.05
            r=sorted(replies)
            info=dict(time=now,mode=mode,local=good,online=now-last<.15,
                      echo=echo if now-last<.15 else None,ack=ack,lost=lost,sent=sent,
                      median=round(r[len(r)//2],2) if r else None,
                      p95=round(r[int(len(r)*.95)],2) if r else None)
            tmp=STAT.with_suffix('.tmp')
            tmp.write_text(json.dumps(info))
            tmp.replace(STAT)

if __name__=='__main__':
    {'send':sender,'receive':receiver}[sys.argv[1]]()
