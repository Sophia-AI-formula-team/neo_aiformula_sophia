"""Pure gate simulation, no publishers."""
from concept_control_gate.core import Gate,ZERO,ZERO_FRAME
def running():
 q=Gate();q.recover_gap=True
 q.enable(True,1.);q.joy(False,ZERO,1.01,1.01,1.01)
 assert q.resume(1.02,1.02)
 q.tick(1.03,1.03)
 for t in (1.04,1.12,1.20):q.motor(ZERO_FRAME,t,t,t)
 assert q.command((1.,0.),1.05,1.25,1.25)=='accepted'
 q.joy(False,ZERO,1.25,1.25,1.25)
 q.motor(ZERO_FRAME,1.26,1.26,1.26)
 assert q.tick(1.27,1.27)==(1.,0.)
 q.motor(bytes([1])*8,1.33,1.33,1.33)
 return q
q=running()
assert q.command((.8,.1),1.19,1.351,1.351)=='accepted'
assert q.tick(1.351,1.351)==(.8,.1)
q=running()
assert q.tick(1.351,1.351)==ZERO
assert q.command((.8,.1),1.19,1.352,1.352)=='accepted'
assert q.tick(1.352,1.352)==ZERO
q.motor(ZERO_FRAME,1.36,1.36,1.36)
assert q.tick(1.37,1.37)==(.8,.1)
q=running()
assert q.command(ZERO,1.19,1.351,1.351)=='accepted'
assert q.tick(1.351,1.351)==ZERO
q=running()
assert q.command((1.1,0.),1.06,1.351,1.351)=='expired_image'
assert q.tick(1.352,1.352)==ZERO
q=running()
assert q.command((.8,.1),1.28,1.76,1.76)=='timed_out'
q=running()
q.joy(True,(-1.,0.),1.34,1.34,1.34)
assert q.command((1.,0.),1.19,1.351,1.351)=='inactive' and q.demand(1.351,1.351)==(-1.,0.)
q=running();q.emergency(True,1.34)
assert q.command((1.,0.),1.19,1.351,1.351)=='inactive' and q.tick(1.351,1.351)==ZERO
print('PASS same-callback replacement, watchdog/zero ACK, stop, stale, long loss, manual, estop')
