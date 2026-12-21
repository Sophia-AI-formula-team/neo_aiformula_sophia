"""Run from SSH only. stdout is exclusively a GDP-framed H.264 channel."""
import ctypes as c
import os, select, subprocess, sys

os.environ['DISPLAY'] = ':0'
X = c.CDLL('libX11.so.6')
T = c.CDLL('libXtst.so.6')
X.XOpenDisplay.restype = c.c_void_p
d = c.c_void_p(X.XOpenDisplay(None))
if not d:
    sys.exit('Cannot open Jetson display :0')
width, height = X.XDisplayWidth(d, 0), X.XDisplayHeight(d, 0)
video = os.dup(1)
os.dup2(2, 1)
pipeline = ('gst-launch-1.0 -q ximagesrc use-damage=false show-pointer=true '
            '! video/x-raw,framerate=60/1 ! nvvidconv '
            '! video/x-raw(memory:NVMM),format=NV12 '
            '! nvv4l2h264enc maxperf-enable=true bitrate=8000000 preset-level=1 insert-vui=true insert-sps-pps=true '
            'iframeinterval=30 idrinterval=30 num-B-Frames=0 poc-type=2 '
            '! video/x-h264,stream-format=byte-stream,alignment=au ! gdppay ! fdsink sync=false fd=' + str(video))
proc = subprocess.Popen(pipeline.split(), pass_fds=(video,), stdin=subprocess.DEVNULL)
os.close(video)
held = set()
def release():
    for fn, code in held:
        getattr(T, fn)(d, code, 0, 0)
    held.clear()
    X.XFlush(d)

buf = b''
try:
    while proc.poll() is None and select.select([0], [], [], 2)[0]:
        chunk = os.read(0, 8192)
        if not chunk:
            break
        buf += chunk
        while b'\n' in buf:
            msg, buf = buf.split(b'\n', 1)
            if msg == b'r':
                release()
            elif msg != b'.':
                op, a, b = msg.split()
                a, b = int(a), int(b)
                if op == b'm':
                    T.XTestFakeMotionEvent(d, 0, min(width-1, max(0,a)), min(height-1,max(0,b)), 0)
                elif (op == b'k' and 8 <= a <= 255) or (op == b'b' and 1 <= a <= 9):
                    fn = 'XTestFakeKeyEvent' if op == b'k' else 'XTestFakeButtonEvent'
                    getattr(T, fn)(d, a, int(bool(b)), 0)
                    (held.add if b else held.discard)((fn, a))
        X.XFlush(d)
finally:
    release()
    proc.terminate()
    try:
        proc.wait(timeout=2)
    except subprocess.TimeoutExpired:
        proc.kill()
    X.XCloseDisplay(d)
