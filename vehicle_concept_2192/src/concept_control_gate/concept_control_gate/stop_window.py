"""连续发零时自动驾驶等待通路。计时不产生任何前进或倒车指令。"""
class StopWindow:
    def __init__(self,lock=3.,recover=5.):
        self.lock=lock
        self.recover=recover
        self.reset()
    def reset(self):
        self.start=None
        self.rest=None
    def note(self,stamp,kind):
        self.observed=(stamp,kind)
    def command(self,stamp,now,v,speed):
        if v>0:
            self.reset()
        elif self.start is None:
            self.start=now
            self.state(now,speed)
    def state(self,now,speed):
        if self.start is None:return 'running'
        if self.rest is None and abs(speed)<=.06:self.rest=now
        if now-self.start<self.lock:return 'waiting'
        if self.rest is None:return 'stopping'
        if now-self.rest<=self.recover:return 'auto_locked_recheck'
        return 'manual_resume'
    def locked(self,now,speed):
        return self.state(now,speed)=='manual_resume'
