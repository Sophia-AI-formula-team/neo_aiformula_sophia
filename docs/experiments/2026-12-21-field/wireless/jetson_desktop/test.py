from link import connect,Gst
import sys,time
p,g=connect(sys.stdin.readline().strip())
sink=g.get_by_name('frames')
g.set_state(Gst.State.PLAYING)
try:
    for i in range(130):
        if i%20==0:p.stdin.write(b'.\n')
        f=sink.emit('try-pull-sample',4*Gst.SECOND)
        if not f:raise RuntimeError('no frames')
        if i==0:print(f.get_caps().to_string());t=time.monotonic()
    print('FPS',129/(time.monotonic()-t))
finally:
    p.stdin.close()
    g.set_state(Gst.State.NULL)
    p.wait(timeout=4)
