import gi, time, os, json
from pathlib import Path
gi.require_version('Gtk','3.0')
from gi.repository import Gtk, GLib
path=Path(os.environ['XDG_RUNTIME_DIR'])/'af-pad.json'
w=Gtk.Window(title='AIFormula · DualShock 4')
w.set_default_size(520,380)
box=Gtk.Box(orientation=Gtk.Orientation.VERTICAL,spacing=14)
box.set_border_width(24)
w.add(box)
def label(text):
    l=Gtk.Label(xalign=0)
    l.set_markup(text)
    box.pack_start(l,False,False,0)
    return l
label('<span size="large"><b>DualShock 4   /   Jetson 回传</b></span>')
mode=label('正在核对车端状态')
status=label('')
stats=label('')
bars=[]
for name in ['左摇杆 X','左摇杆 Y','L2','右摇杆 X','右摇杆 Y','R2']:
    row=Gtk.Box(spacing=10)
    box.pack_start(row,False,False,0)
    row.pack_start(Gtk.Label(label=name,xalign=0,width_chars=10),False,False,0)
    bar=Gtk.ProgressBar()
    row.pack_start(bar,True,True,0)
    value=Gtk.Label(width_chars=7,xalign=1)
    row.pack_start(value,False,False,0)
    bars.append((bar,value))
keys=label('')
keys.set_line_wrap(True)
label('<small>关闭窗口不会停止控制。紧急情况请使用实体急停。</small>')
def refresh():
    try: d=json.loads(path.read_text())
    except (OSError,ValueError): d={}
    fresh=time.monotonic()-d.get('time',-10)<.25
    live=fresh and d['online']
    a=d.get('echo') if live else None
    msg='发送已停止' if not fresh else '等待车端回复' if not live else '等待手柄连接' if not a else '专网已连接   ·   收到手柄数据'
    mode.set_markup(('<b>'+{'live':'实车原话题已接入 · 操作可能驱动车辆','test':'隔离验证 · 未接入实车','waiting':'已暂停 · 请松开全部按键并回中','monitor':'仅回传 · 未接入实车'}.get(d.get('mode'),'未知')+'</b>') if live else '未收到车端确认')
    status.set_markup('<b>'+msg+'</b>')
    stats.set_text(('往返中位数 %.2f ms    P95 %.2f ms    回传 %d    超时 %d'%(d['median'],d['p95'],d['ack'],d['lost'])) if live else '—')
    for i,(bar,v) in enumerate(bars):
        x=a[i]/32767 if a else 0
        bar.set_fraction(min(1,max(0,(1+x)/2)) if a else 0)
        v.set_text(('%d%%'%round(50*(1+x)) if i in (2,5) else '%+.2f'%x) if a else '—')
    names='× ○ △ □ L1 R1 L2 R2 SHARE OPTIONS PS L3 R3'.split()
    buttons=[name for i,name in enumerate(names) if a and a[8]&(1<<i)]
    if a:
        if a[6]:buttons.append('←' if a[6]<0 else '→')
        if a[7]:buttons.append('↑' if a[7]<0 else '↓')
    keys.set_text('按键     '+('   '.join(buttons) or '—'))
    return True
w.connect('destroy',Gtk.main_quit)
refresh()
GLib.timeout_add(50,refresh)
w.show_all()
Gtk.main()
