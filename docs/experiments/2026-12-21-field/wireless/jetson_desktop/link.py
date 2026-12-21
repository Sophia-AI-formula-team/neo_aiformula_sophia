import os, shlex, subprocess
from pathlib import Path
import gi
gi.require_version('Gst','1.0')
from gi.repository import Gst
Gst.init(None)

def connect(password):
    script = Path(__file__).with_name('host.py').read_text()
    r, w = os.pipe()
    try:
        os.write(w, password.encode()+b'\n')
        p = subprocess.Popen(['sshpass','-d',str(r),'ssh','-T','-b','192.168.30.2',
            '-o','StrictHostKeyChecking=yes','-o','ConnectTimeout=4','-o','Compression=no',
            '-o','ServerAliveInterval=2','-o','ServerAliveCountMax=2',
            'control@192.168.30.3','python3 -u -c '+shlex.quote(script)],
            pass_fds=(r,),stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=0)
    finally:
        os.close(r)
        os.close(w)
    pipe = Gst.parse_launch(f'fdsrc fd={p.stdout.fileno()} blocksize=4096 ! gdpdepay ! '
        'avdec_h264 max-threads=1 ! videoconvert ! video/x-raw,format=BGRx ! '
        'appsink name=frames max-buffers=1 drop=true sync=false emit-signals=true')
    return p,pipe
