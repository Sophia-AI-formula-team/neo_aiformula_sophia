#!/usr/bin/python3
import cairo, gi, time, sys
gi.require_version('Gtk','3.0')
from gi.repository import Gtk, Gdk, GLib
from link import connect, Gst

class Desktop(Gtk.Window):
    def __init__(self, password):
        super().__init__(title='AIFormula · Jetson')
        self.set_default_size(1024, 800)
        self.last = self.start = time.monotonic()
        self.frame = None
        self.count = 0
        self.full = self.closed = self.pending = False
        self.active = True
        self.keys = set()
        self.scroll = 0
        box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL)
        self.add(box)
        self.area = Gtk.DrawingArea()
        self.area.set_size_request(320,240)
        self.status = Gtk.Label(label='正在连接 Jetson  ·  192.168.30.3')
        self.status.set_margin_top(6)
        self.status.set_margin_bottom(6)
        box.pack_start(self.area,True,True,0)
        box.pack_start(self.status,False,False,0)
        self.area.add_events(Gdk.EventMask.POINTER_MOTION_MASK | Gdk.EventMask.BUTTON_PRESS_MASK |
            Gdk.EventMask.BUTTON_RELEASE_MASK | Gdk.EventMask.SCROLL_MASK | Gdk.EventMask.SMOOTH_SCROLL_MASK)
        self.area.connect('draw',self.draw)
        for event in ['motion-notify-event','button-press-event','button-release-event','scroll-event']:
            self.area.connect(event,self.mouse)
        self.connect('key-press-event',self.key)
        self.connect('key-release-event',self.key)
        self.connect('focus-out-event',self.release)
        self.connect('destroy',self.stop)
        self.proc,self.pipe = connect(password)
        self.pipe.get_by_name('frames').connect('new-sample',self.receive)
        bus=self.pipe.get_bus()
        bus.add_signal_watch()
        bus.connect('message::error',lambda *args:self.fail())
        bus.connect('message::eos',lambda *args:self.fail())
        self.pipe.set_state(Gst.State.PLAYING)
        GLib.timeout_add(400,self.tick)
        self.show_all()

    def receive(self,sink):
        sample=sink.emit('pull-sample')
        caps=sample.get_caps().get_structure(0)
        buf=sample.get_buffer()
        self.frame=(bytearray(buf.extract_dup(0,buf.get_size())),caps.get_value('width'),caps.get_value('height'))
        self.last=time.monotonic()
        self.count+=1
        if not self.pending:
            self.pending=True
            GLib.idle_add(self.refresh)
        return Gst.FlowReturn.OK

    def refresh(self):
        self.pending=False
        if not self.closed:self.area.queue_draw()

    def geometry_for(self,w,h):
        a=self.area.get_allocation()
        s=min(a.width/w,a.height/h)
        return s,(a.width-w*s)/2,(a.height-h*s)/2

    def draw(self,widget,cr):
        cr.set_source_rgb(.03,.04,.05)
        cr.paint()
        if not self.frame:return
        data,w,h=self.frame
        s,x,y=self.geometry_for(w,h)
        cr.translate(x,y)
        cr.scale(s,s)
        surface=cairo.ImageSurface.create_for_data(data,cairo.FORMAT_RGB24,w,h)
        cr.set_source_surface(surface,0,0)
        cr.paint()

    def send(self,msg):
        if self.closed:return
        try:self.proc.stdin.write((msg+'\n').encode())
        except (BrokenPipeError,OSError):GLib.idle_add(self.fail)

    def release(self,*args):
        self.keys.clear()
        self.send('r')

    def ready(self):
        return self.active and self.frame and time.monotonic()-self.last<.4

    def mouse(self,widget,e):
        if not self.ready():return True
        _,w,h=self.frame
        s,x,y=self.geometry_for(w,h)
        u,v=int((e.x-x)/s),int((e.y-y)/s)
        if e.type==Gdk.EventType.BUTTON_RELEASE:
            self.send(f'b {e.button} 0')
            return True
        if not (0<=u<w and 0<=v<h):return True
        self.send(f'm {u} {v}')
        if e.type==Gdk.EventType.BUTTON_PRESS:
            self.send(f'b {e.button} 1')
        if e.type==Gdk.EventType.SCROLL:
            if e.direction==Gdk.ScrollDirection.SMOOTH:
                self.scroll+=e.delta_y
                if abs(self.scroll)<1:return True
                b=5 if self.scroll>0 else 4
                self.scroll=0
            else:b=4+int(e.direction)
            self.send(f'b {b} 1\nb {b} 0')
        return True

    def key(self,widget,e):
        down=e.type==Gdk.EventType.KEY_PRESS
        code=e.hardware_keycode
        if e.keyval in (Gdk.KEY_F11,Gdk.KEY_F12):
            if down and code not in self.keys:
                self.release()
                if e.keyval==Gdk.KEY_F11:
                    self.full=not self.full
                    self.fullscreen() if self.full else self.unfullscreen()
                else:self.active=not self.active
                self.keys.add(code)
            if not down:self.keys.discard(code)
        elif self.ready() and 8<=code<=255:
            if not down or code not in self.keys:self.send(f'k {code} {int(down)}')
            (self.keys.add if down else self.keys.discard)(code)
        return True

    def tick(self):
        if self.closed:return False
        now=time.monotonic()
        if now-self.last> (3 if self.frame else 10):
            self.fail()
            return False
        if now-self.last>.4:self.release()
        else:self.send('.')
        if now-self.start>=1:
            mode='可操作' if self.active else '仅观看'
            self.status.set_text(f'Jetson   192.168.30.3    ·    {self.count/(now-self.start):.0f} fps    ·    {mode}    |    F11 全屏    F12 切换控制')
            self.start,self.count=now,0
        return True

    def fail(self):
        if self.closed:return
        self.stop()
        dialog=Gtk.MessageDialog(transient_for=self,modal=True,message_type=Gtk.MessageType.ERROR,
            buttons=Gtk.ButtonsType.CLOSE,text='远程桌面连接已断开')
        dialog.format_secondary_text('请检查 AIFormula-Link、control 的 SSH 密码和 Jetson 的 :0 桌面。')
        dialog.run()
        dialog.destroy()
        self.destroy()

    def stop(self,*args):
        if not self.closed:
            self.release()
            self.closed=True
            self.proc.stdin.close()
            self.pipe.set_state(Gst.State.NULL)
            self.proc.stdout.close()
        if args:Gtk.main_quit()

def launch():
    dlg=Gtk.Dialog(title='AIFormula · Jetson 远程桌面')
    dlg.add_buttons('取消',Gtk.ResponseType.CANCEL,'连接',Gtk.ResponseType.OK)
    dlg.set_default_response(Gtk.ResponseType.OK)
    box=dlg.get_content_area()
    box.set_border_width(20)
    box.set_spacing(12)
    box.add(Gtk.Label(label='车地专网   ·   control@192.168.30.3'))
    entry=Gtk.Entry(visibility=False,placeholder_text='Jetson SSH 密码',activates_default=True)
    box.add(entry)
    dlg.show_all()
    ok=dlg.run()==Gtk.ResponseType.OK
    password=entry.get_text()
    entry.set_text('')
    dlg.destroy()
    if ok:
        window=Desktop(password)
        del password
        Gtk.main()
if __name__=='__main__':launch()
