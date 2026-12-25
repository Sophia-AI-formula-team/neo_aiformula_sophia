"""2.19 的传感器入口。返回控制请求，绝不持有 CAN、ROS 或任何输出权限。"""
import math,time,copy
import numpy as np
from concept_field.control import FieldController,Decision,motion,MAX_CAPTURE_AGE
from concept_field import laps
from concept_field.time_teacher import Student
from concept_field.road_memory import Road
from .timed_traction import Traction
from concept_field.contact import Contact
from concept_field.lap_record import observe
from concept_control_gate.limits import steering

class FieldCycle:
    def __init__(self,settings):
        self.settings=settings
        self.limit,self.survey=settings.flying,settings.first
        self.odom=None
        self.heading=0.
        self.follow=None
        if settings.controller=='lya':
            from .lya import ThreePointLYA
            self.follow=ThreePointLYA(settings.lya_max)
        laps.init()
        self.reset()
    def inherit_map(self,old):
        # The survey owns geometry and lap records only. Never reuse an
        # actuator request, local obstacle filter or planner after a stop.
        m=old.local.memory
        m.response=self.ctrl.response
        m.proposal=None
        m.weight=0.
        m.audit.update(alpha=0.)
        self.ctrl.local.memory=m

    def reset(self):
        # 停车必须立刻返回。每个实例只在初始化读模型，复位不再触碰磁盘。
        if hasattr(self,'pristine'):
            old=self.ctrl
            self.ctrl,self.traction,self.contact=copy.deepcopy(self.pristine)
            self.inherit_map(old)
            self.last=self.last_aux=None
            self.enabled=False
            return
        self.ctrl=c=FieldController('C',self.limit)
        c.response.configure(self.limit,'adaptive',self.survey)
        c.response.turn_limit=self.settings.turn
        c.local=Road(c.local,c.response,self.limit,True)
        c.local.memory=laps.Survey(True,c.response)
        c.planner.value=Student(c.planner.value)
        self.pace=None
        self.traction=Traction()
        self.contact=Contact()
        self.pristine=copy.deepcopy((self.ctrl,self.traction,self.contact))
        self.last=None
        self.last_aux=None
        self.enabled=False
    def gate(self,record):
        # 接管、急停或重新授权时不能延用上一次自动驾驶的动作及路线。
        was=self.enabled
        try:self.ctrl.response.gate(record)
        except (KeyError,ValueError,TypeError,OverflowError,ArithmeticError):
            self.reset()
            raise
        # Response adaptation pauses on a brief gap in valid feedback. That
        # alone does not revoke authority. Keep sample_gap and stop() resets.
        self.enabled=bool(record.get('output_enabled') and not record.get('paused',True)
            and not record.get('estop',True) and not record.get('manual_held',True)
            and record.get('state_fresh') and record.get('joy_fresh'))
        if was and not self.enabled:self.reset()
    def stop(self,why):
        if self.last is not None or self.enabled:self.reset()
        return Decision(why)
    def step(self,stamp,now,state,bgr,road,lane,det):
        try:return self._step(stamp,now,state,bgr,road,lane,det)
        except Exception as exc:
            self.reset()
            self.fault=repr(exc)
            return Decision('processing_fault')
    def _step(self,stamp,now,state,bgr,road,lane,det):
        # 由外部驱动在提交时再次核对原始图像戳，不得给本帧补写新时间。
        feed=motion(state,now)
        if self.last is not None and stamp<=self.last:return self.stop('invalid_order')
        if not 0<=now-stamp<=260_000_000:return self.stop('camera_expired')
        if not feed:return self.stop('state_unavailable')
        if bgr is None or bgr.shape!=(360,640,3)or float(bgr[::12,::12].std())<3:return self.stop('image_blank')
        if self.last is not None and stamp-self.last>300_000_000:return self.stop('sample_gap')
        self.last=stamp
        c=self.ctrl;m=c.response;memory=c.local.memory
        v,w=feed
        if not (math.isfinite(v) and math.isfinite(w)):return self.stop('bad_motion')
        if self.settings.measure_only:
            # Only extract the visible road. No planner or actuator request.
            if -.15<=v<=self.limit+.5 and abs(w)<=1.35:
                c.local.get(stamp*1e-9,road,lane,bgr,v,w)
                if hasattr(memory,'view'):observe(memory,None)
            from .opti_oa import FieldOa
            if not hasattr(c,'oa_planner'):c.oa_planner=FieldOa()
            _,view=c.oa_planner.step(stamp,bgr,road,lane,det,memory)
            return Decision('manual_measurement_only',oa_view=view)
        m.observe(state,now)
        # 试车器的训练刻度为 100 ms。摄像头更快时，规划仍逐帧执行。
        elapsed=(stamp-self.last_aux)*1e-9 if self.last_aux is not None else None
        sampled=elapsed is None or elapsed>=.080
        m.review_cap=self.limit if memory.map is not None else self.survey
        m.min_command=self.settings.floor(feed[0])
        if self.odom is not None and 0<=now-self.odom[0]<=200_000_000:
            self.heading=self.odom[1]
        elif c.last_stamp:
            self.heading+=w*(stamp-c.last_stamp)*1e-9
        old=float(m.brake)
        try:
            if sampled:
                if elapsed is not None and elapsed>.125:
                    self.traction=Traction();self.contact=Contact()
                if elapsed is not None and elapsed<=.125:
                    # 将当前采样间隔等效到光流算法使用的 0.10 s。
                    self.traction.period=elapsed
                self.last_aux=stamp
                v,m.max_ground=self.traction.step(bgr,v,w)
                m.slip=self.traction.risk
                m.drift=self.traction.audit.get('slip_fit',0.) if self.settings.lateral else 0.
                source=min(state['wheel_source_ns'],state['gyro_source_ns'])
                held=next((pair[1:] for pair in reversed(m.buf) if 0<=source-pair[0]<=65_000_000),None) if m.enabled else None
                self.contact.update(m,v,w,held,self.traction.audit)
                self.brake=float(m.brake)
            else:m.brake=min(old,self.brake)
            if self.pace is not None:self.pace.before()
            d=c.decide(stamp,(now-stamp)*1e-9,road,lane,det,v,w,bgr)
            if d.report and memory.map is None and d.report.get('plan_depth') and not d.seen:
                if not hasattr(memory,'depth_history'):memory.depth_history=[]
                memory.depth_history.append(float(d.report['plan_depth']))
            if hasattr(memory,'view'):
                observe(memory,d)
                if memory.map is not None:
                    if self.pace is None:self.pace=laps.Pace(memory,self.survey)
                    self.pace.after(d)
            if d.report is not None:
                d.report.update(controller=self.settings.controller,phase_cap=m.review_cap,
                                minimum=m.min_command,lateral=self.settings.lateral,
                                drift=getattr(m,'drift',0.),turn_limit=m.turn_limit,
                                contact=self.traction.audit,gyro=w)
            if self.follow and d.speed>0.:
                self.track(d,v,w,(now-stamp)*1e-9)
            if not self.valid(d):return self.stop('invalid_request')
            return d
        finally:m.brake=old
    def track(self,d,v,w,age):
        from .lya import route_points
        from .race27 import contingency,stopdist
        c=self.ctrl
        m=c.response
        report=d.report
        curve=report['paths'][report['choice']]
        try:
            d.points,report['image_points']=route_points(curve,w,age)
        except ValueError:
            d.reason='insufficient_lya_path';d.speed=d.yaw=0.;c.clean=0
            return
        # 选中路径的速度同时进入原控制律的纵向和转向项。安全上限仍独立生效。
        route_v=min(m.review_cap,d.speed)
        (speed,turn),trace=self.follow(d.points,route_v,self.heading,m.min_command,route_v)
        report['lya']=trace
        # LYA 有自己的 v、ω。换算成试车预测的真实转向率后，重新检查持有再归零的占用。
        gv,gr=m.gain
        table=m.table
        table.v=v
        tau,curve_rate=table.evaluate(gr,m.tau[1])
        ground=speed*gv
        ay=getattr(table,'ay',6.)/max(.1,v,ground)
        low,high=np.interp([-ay,ay],curve_rate,table.commands)
        applied=steering(speed,float(np.clip(turn,low,high)),m.turn_limit)
        predicted=float(np.interp(applied,table.commands,curve_rate))
        origin=(v*age,.5*v*w*age*age,w*age)
        edge,gap=contingency(d.path,d.seen,v,w,age,m,np.array([ground]),np.array([predicted]),tau,origin)
        trace.update(yaw_prediction=predicted,edge=float(edge[0]),clearance=float(gap[0]),limited=applied)
        if (not np.isfinite([predicted,edge[0],gap[0]]).all() or abs(predicted)>ay+1e-6
            or min(edge[0],gap[0])<0 or stopdist(max(v,ground),age,m.brake)>report['plan_depth']+.01):
            d.reason='lya_stop_envelope';speed=applied=0.;c.clean=0
        d.speed,d.yaw=speed,applied
        c.planner.last_speed,c.planner.last_rate=speed,applied
    def valid(self,d):
        v,r=d.speed,d.yaw
        return (v==0 and r==0) or (self.ctrl.response.min_command<=v<=self.ctrl.response.review_cap and abs(r)<=self.settings.turn and abs(steering(v,r)-r)<=1e-7)
    def finish(self,stamp,issued,d):
        if not 0<=issued-stamp<=260_000_000:return self.stop('camera_expired')
        return d
