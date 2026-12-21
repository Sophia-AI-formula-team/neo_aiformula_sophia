"""Single-owner field planner. Image timestamp survives every hop to the gate."""
from collections import deque
import json, math, time
from threading import Condition, Thread, RLock

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from geometry_msgs.msg import Pose2D, PoseArray, Pose, TwistStamped
from std_msgs.msg import String, UInt8MultiArray
from sensor_msgs.msg import CompressedImage

from concept_yolop.frame_codec import LOCAL_FRAME_TOPIC, decode_local_frame
from concept_yolop.geometry import HONDA,CALIBRATED
from .control import FieldController,Decision,motion,MAX_CAPTURE_AGE
from .perception import pixel
from .opti_oa import render

from dataclasses import replace
from types import SimpleNamespace


def raw_detections(frame):
    """Detector output before tracking or ground filtering, in input pixels."""
    rows=[]
    for box,label,score in zip(frame.get('boxes',()),frame.get('labels',()),frame.get('scores',())):
        try:
            a,b,x,y=map(float,box)
            k=int(label)
            prob=float(score)
        except (TypeError,ValueError,OverflowError):
            continue
        if x>a and y>b and 0<prob<=1 and np.isfinite([a,b,x,y]).all():
            rows.append(dict(class_id=k,score=prob,xyxy=[a,b,x,y]))
    return rows


def vmin_view(frame,seen,feed,age):
    from .perception import corridor,risk,BODY_W
    from .objects27 import detections
    # Check the straight stopping corridor, including weak detections such as F01.
    p,why=corridor(frame['road'],frame['lane'],bgr=frame['bgr'],short=True)
    if why!='ok':return why
    weak,_=detections(frame,frame['road'],frame['lane'],frame['bgr'])
    candidates=tuple(seen)+tuple(q for q in weak if q.score>=.30)
    if any(-.5<o.x<2.5 and abs(o.y)<BODY_W+.25+o.radius for o in candidates):
        return 'probe_blocked'
    return risk(p,.50,0.,seen,feed[0],age)[0]


def measurement_view(driver,d,frame,ns,age,feed):
    """Use the planner's obstacle pipeline with separate, measurement-only history."""
    from .race27 import Objects,exposure_motion
    state=getattr(driver,'measurement_state',None)
    if state is None or state.settings is not driver.settings or not 0<ns-state.stamp<=300_000_000:
        state=SimpleNamespace(settings=driver.settings,stamp=None,objects=Objects())
        driver.measurement_state=state
    dt=(ns-state.stamp)*1e-9 if state.stamp is not None else .1
    v,w=exposure_motion(state,ns,age,*feed,dt)
    seen=state.objects.update(frame,frame['road'],frame['lane'],frame['bgr'],dt,v,w)
    state.stamp=ns
    occupancy=[dict(label=int(o.kind),raw=int(o.raw_kind),via=o.origin,
                    box=o.box if not o.age else (),age=float(o.age),hits=int(o.hits),
                    score=float(o.score),peak=float(o.peak),bound=float(o.radius),
                    x=float(o.x),y=float(o.y)) for o in seen]
    return replace(d,seen=seen,report=dict(measure_only=True,occupancy=occupancy,
                   admission=state.objects.audit))


VIEW_TOPIC='/concept/view/camera/compressed'


class Driver(Node):
    def __init__(self):
        super().__init__('field_drive',namespace='/concept')
        self.profile=self.declare_parameter('field_profile','C').value
        self.speed=self.declare_parameter('target_speed_mps',1.2).value
        from .cycle import FieldCycle
        from concept_control_gate.session import Settings
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import Twist
        if self.profile!='C':raise ValueError('select the shared Concept planner')
        self.settings=Settings.read(self.speed)
        self.auto_active=False
        self.cycle=FieldCycle(self.settings)
        self.controller=self.cycle.ctrl
        self.declare_parameter('run_mode','shadow')
        self.create_subscription(Odometry,'/aiformula_sensing/gyro_odometry_publisher/odom',self.on_odom,1)
        self.plan=self.create_publisher(String,'/concept/plan',1)
        self.config_id=''
        if self.profile=='C':
            self.targets=self.create_publisher(PoseArray,'/concept/field/triplet',1)
            self.points=[self.create_publisher(Pose2D,'/concept/field/processed_point_'+k,1) for k in 'abc']
            self.raw=self.create_publisher(Twist,'/concept/lya/raw',1)
            self.stamped=self.create_publisher(TwistStamped,'/concept/lya/stamped',1)
            self.ref=self.create_publisher(Pose2D,'/concept/lya/filtered_lane_pose',1)
            self.rate=self.create_publisher(Pose2D,'/concept/lya/filtered_omega_t',1)
        self.cmd=self.create_publisher(TwistStamped,'/concept/auto_cmd',1)
        self.decisions=self.create_publisher(String,'/concept/decision',5)
        qos=QoSProfile(depth=1,reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.lap_pub=self.create_publisher(String,'/concept/view/lap_map',qos)
        self.input_view=self.create_publisher(CompressedImage,"/concept/view/input/compressed",qos)
        self.overlay=self.create_publisher(CompressedImage,VIEW_TOPIC,qos)
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from .road_memory import SurveyOdometry
        self.survey_odom=SurveyOdometry()
        self.state_group=MutuallyExclusiveCallbackGroup()
        self.create_subscription(String,'/concept/vehicle_state',self.on_state,1,callback_group=self.state_group)
        self.trail=deque(maxlen=4000)
        self.map_at=-math.inf
        self.inline=self.declare_parameter('inline_vision',False).value
        self.guard=RLock()
        if not self.inline:
            self.create_subscription(UInt8MultiArray,LOCAL_FRAME_TOPIC,self.on_frame,qos)
        self.state=None
        if self.profile=='C':
            self.create_subscription(String,'/concept/gate/status',self.on_gate,4)
        self.last_stamp=0
        self.history=deque(maxlen=90)
        self.err_at=-math.inf
        self.ready=Condition()
        self.pending=None
        self.pending_map=None
        self.done=False
        self.thread=Thread(target=self.preview,daemon=True)
        self.inbox=Condition()
        self.latest_observation=None
        self.worker=None
        self.thread.start()
        if self.inline:
            self.worker=Thread(target=self.plan_latest,daemon=True)
            self.worker.start()
        self.count=0

    def on_odom(self,msg):
        q=msg.pose.pose.orientation
        h=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        if math.isfinite(h):
            self.cycle.odom=(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,h)

    def on_gate(self,msg):
        with self.guard:self._gate(msg)

    def _gate(self,msg):
        try:
            data=json.loads(msg.data)
            self.vmin_at=time.monotonic() if data.get('vmin_active') else -math.inf
            self.auto_active=bool(data.get('output_enabled') and not (data.get('manual_held') or data.get('paused') or data.get('estop')))
            if data.get('settings') and (data.get('config_id','')!=self.config_id or
                    data['settings']!=json.loads(self.settings.encode())):
                from concept_control_gate.session import Settings
                from .cycle import FieldCycle
                updated=Settings(**data['settings'])
                if self.auto_active:raise ValueError('settings_changed_while_driving')
                if updated!=self.settings:
                    old=self.cycle
                    self.cycle=FieldCycle(updated)
                    self.cycle.inherit_map(old.ctrl)
                    self.cycle.odom=old.odom
                    self.cycle.pace=old.pace
                    self.speed=updated.flying
                    self.settings=updated
                self.config_id=data.get('config_id','')
            self.cycle.gate(data);self.controller=self.cycle.ctrl
        except Exception as exc:
            self.controller.response.pause()
            self.error(exc)

    def on_state(self,msg):
        self._state(msg)

    def _state(self,msg):
        try:
            record=json.loads(msg.data)
            self.state=record if record['sample_mode']=='independent_live' and record['valid'] is True else None
        except (KeyError,ValueError,TypeError):
            self.state=None
        try:self.survey_odom.add(self.state)
        except (KeyError,ValueError,TypeError,ArithmeticError):pass

    def error(self,err):
        now=time.monotonic()
        if now-self.err_at>2:
            self.get_logger().error('field frame: '+str(err))
            self.err_at=now

    def on_observation(self,stamp,frame_id,profile,bgr,road,lane,det):
        # The inference callback must not wait for trajectory search. Own all
        # network buffers before the next GPU inference can reuse them.
        ns=stamp.sec*1_000_000_000+stamp.nanosec
        frame=dict(det,bgr=bgr.copy(),road=road.copy(),lane=lane.copy())
        for key in ('boxes','labels','scores'):
            frame[key]=np.array(det[key],copy=True)
        item=(time.monotonic_ns(),ns,frame_id,profile,frame,dict(self.camera.frame_timing_ms))
        with self.inbox:
            if self.done:return
            if self.latest_observation is None or ns>self.latest_observation[1]:
                self.latest_observation=item
                self.inbox.notify()

    def plan_latest(self):
        while True:
            with self.inbox:
                self.inbox.wait_for(lambda:self.done or self.latest_observation is not None)
                if self.done:return
            with self.guard:
                with self.inbox:
                    if self.done:return
                    item=self.latest_observation
                    self.latest_observation=None
                try:
                    self.process(self.get_clock().now().nanoseconds,*item)
                except Exception as exc:
                    if self.done:return
                    self.error(exc)
                    self.pause_invalid('planning_fault')
                    self.cycle.reset()
                    self.controller=self.cycle.ctrl

    def on_frame(self,msg):
        entry=self.get_clock().now().nanoseconds
        started=time.monotonic_ns()
        try:
            ns,frame_id,profile,frame,tm=decode_local_frame(msg.data)
        except Exception as exc:
            self.error(exc)
            self.cycle.reset();self.controller=self.cycle.ctrl
            # 没有可信图像戳就发独立暂停，绝不用当前时间伪造图像。
            self.pause_invalid('invalid_packet')
            return
        self.process(entry,started,ns,frame_id,profile,frame,tm)

    def process(self,entry,started,ns,frame_id,profile,frame,tm):
        if ns<=self.last_stamp:
            return
        self.last_stamp=ns
        age=(entry-ns)*1.e-9
        state=self.state
        feed=None
        stamp_now=time.monotonic_ns()
        try:
            feed=motion(state,entry)
            if profile not in (HONDA,CALIBRATED):
                d=Decision('geometry_unverified')
            elif not 0<=age<=MAX_CAPTURE_AGE:
                d=Decision('camera_expired')
            elif not feed:
                d=Decision('state_unavailable')
            elif tm.get('raw_spatial_std',0.)<3. or float(frame['bgr'][::12,::12].std())<3.:
                # 原图信息缺失或没有空间对比度，S 也必须停。
                d=Decision('image_blank')
            else:
                self.cycle.ctrl.local.memory.odometry=self.survey_odom
                d=self.cycle.step(ns,entry,state,frame['bgr'],frame['road'],frame['lane'],frame)
                if d.reason=='processing_fault':self.error(self.cycle.fault)
            if d.reason in ('geometry_unverified','camera_expired','state_unavailable','image_blank'):
                self.cycle.stop(d.reason)
            self.controller=self.cycle.ctrl
        except Exception as exc:
            self.error(exc)
            self.cycle.reset();self.controller=self.cycle.ctrl
            d=Decision('processing_fault')
        # Measurement history stays separate from the normal controller.
        if self.settings.measure_only and d.reason=='manual_measurement_only':
            try:
                d=measurement_view(self,d,frame,ns,age,feed)
                why=vmin_view(frame,d.seen,feed,age)
                d.report['vmin_view']=why
                if why=='ok' and time.monotonic()-getattr(self,'vmin_at',-math.inf)<.20:
                    # Maximum authorized by this image. Gate applies the lower trial step.
                    d=replace(d,speed=.50,reason='vmin_probe')
            except Exception as exc:
                self.measurement_state=None
                self.error(exc)
                d=replace(d,report=dict(measure_only=True,measurement_error=type(exc).__name__))
        else:
            self.measurement_state=None
        end=time.monotonic_ns()
        issued=self.get_clock().now().nanoseconds
        if not 0<=issued-ns<=260_000_000:
            d=replace(self.cycle.stop('camera_expired'),oa_view=d.oa_view)
        if d.reason in ('processing_fault','geometry_unverified','camera_expired','state_unavailable','image_blank','invalid_request','invalid_order'):
            # 过期图像仍发原时间戳的零；自动恢复权限仅由门控的独立时钟决定。
            if not (self.profile=='C' and d.reason in ('camera_expired','state_unavailable') and 0<ns<issued):
                self.pause_invalid(d.reason)
        out=TwistStamped()
        out.header.frame_id='base_link'
        out.header.stamp.sec,out.header.stamp.nanosec=divmod(ns,10**9)
        out.twist.linear.x=float(d.speed)
        out.twist.angular.z=float(d.yaw)
        # 控制指令优先。显示、诊断、三点镜像均不在首次发布的关键路径上。
        if self.done:return
        self.cmd.publish(out)
        self.count+=1
        self.history.append(issued)
        trace=(d.report or {}).get('lya')
        self.plan.publish(String(data=json.dumps(dict(capture_ns=ns,mode=self.settings.controller,reason=d.reason,
            path=(d.report['paths'][d.report['choice']] if (d.report or {}).get('paths') else []),
            sent=[d.speed,d.yaw]),default=lambda x:x.tolist(),allow_nan=False)))
        if trace and d.points:
            a,b,h=trace['target']
            self.ref.publish(Pose2D(x=float(a),y=float(b),theta=float(h)))
            self.rate.publish(Pose2D(x=float(h),y=float(trace['theta_2']),theta=float(trace['omega_t'])))
            u=TwistStamped();u.header=out.header
            u.twist.linear.x,u.twist.angular.z=map(float,trace['request'])
            self.raw.publish(u.twist);self.stamped.publish(u)
            group=PoseArray()
            group.header=out.header
            for pub,(x,y) in zip(self.points,d.points):
                pub.publish(Pose2D(x=x,y=y,theta=0.))
                p=Pose()
                p.position.x,p.position.y=x,y
                p.orientation.w=1.
                group.poses.append(p)
            self.targets.publish(group)
        road=d.path
        if self.profile=='C' and d.report is not None and not self.settings.measure_only:
            d.report['observed_road']=self.controller.local.stats
            # 与同一次前向推理绑定。仅在指令发布后生成，保留原始框供会后分清识别误报和轨迹冲突。
            minimum=self.controller.objects.admission.follow_min
            d.report['person_boxes']=sorted(([float(s),list(map(float,b))]for b,k,s in zip(
                frame['boxes'],frame['labels'],frame['scores']) if int(k)==1 and float(s)>=minimum),reverse=True)
            d.report['ground_review']=self.controller.objects.review
            d.report['lateral_motion']=[[o.x,o.y,o.vy,o.age,o.hits] for o in d.seen]
        from .fast27 import NATIVE
        audit=dict(geometry_backend='native' if NATIVE else 'numpy',link='inline' if self.inline else 'dds',vision=__import__('os').environ.get('CONCEPT_VISION','B14'),version='2.19.2',controller=self.settings.controller,profile=self.profile,seq=self.count,capture_ns=ns,issued_ns=issued,
                   config_id=self.config_id,settings=json.loads(self.settings.encode()),
                   stop_evidence=d.stop_evidence() if not d.speed else None,
                   image_frame=frame_id,geometry=profile,reason=d.reason,requested=[d.speed,d.yaw],
                   observed=feed,stop_m=d.stop,reference=d.points,tracking=d.report,
                   raw_spatial_std=tm.get('raw_spatial_std'),
                   wheel_ns=(state or {}).get('wheel_source_ns'),gyro_ns=(state or {}).get('gyro_source_ns'),
                   near_margin_m=road.near_margin if road else None,
                   repaired_rows=road.repaired if road else (),
                   blocking=[[o.kind,o.x,o.y,o.age,o.score] for o in d.blockers],
                   speed_setting=self.speed,objects=[[o.kind,o.x,o.y,o.radius,o.age,o.score] for o in d.seen],
                   dt_ms=dict(input=tm.get('capture_to_image_callback'),inference=tm.get('inference'),
                              prepare=tm.get('decode_and_projection'),codec=(stamp_now-started)/1e6,
                              transfer=started/1e6-tm.get('local_send_monotonic_ms',started/1e6),
                              planning=(end-stamp_now)/1e6,request=(issued-ns)/1e6))
        if self.settings.measure_only:
            audit['raw_detections']=raw_detections(frame)  # offline diagnostics only
        audit['dt_ms']['after_request']=(time.monotonic_ns()-end)*1e-6
        self.decisions.publish(String(data=json.dumps(audit,default=lambda v:v.tolist(),separators=(',',':'),allow_nan=False)))
        # Map data stays off the controller's /decision stream.
        if time.monotonic()-self.map_at>=.20 and self.lap_pub.get_subscription_count():
            self.map_at=time.monotonic()
            try:
                view=self.lap_view(d)
                view['capture_ns']=ns
                # Only the immutable display snapshot crosses to the JPEG worker.
                with self.ready:
                    self.pending_map=view
                    self.ready.notify()
            except Exception as exc:self.error(exc)
        if self.overlay.get_subscription_count() or self.input_view.get_subscription_count():
            with self.ready:
                self.pending=(out.header.stamp,frame_id,frame,d)
                self.ready.notify()

    def lap_view(self,d=None):
        m=self.cycle.ctrl.local.memory
        x,y=map(float,m.xy)
        if not self.trail or math.hypot(x-self.trail[-1][0],y-self.trail[-1][1])>=.12:
            self.trail.append((x,y,int(self.auto_active)))
        history=m.history
        # Cross sections are effective widths after body and uncertainty
        # margins. False support marks a break, never bridge it with a lane.
        sections=[];reference=[];pace=[];phase=None
        if m.map is None:
            rows=history[::max(1,(len(history)+299)//300)]
            if rows and rows[-1] is not history[-1]:rows.append(history[-1])
            if rows:
                a=np.asarray(rows)
                side=np.stack([-np.sin(a[:,3]),np.cos(a[:,3])],axis=1)
                valid=np.r_[True,np.diff(a[:,0])<np.maximum(3.,a[1:,4:6].mean(1))]
                sections=np.column_stack((a[:,1:3],side,a[:,4:6].clip(0),valid)).round(3).tolist()
        else:
            track=m.map
            div=track['center']
            sections=np.column_stack((div,track['normal'],track['widths'].clip(0),track['paired'])).round(3).tolist()
            reference=(div+track['normal']*track['line'][:,None]).round(3).tolist()
            pace=np.asarray(m.plan['pace']).round(2).tolist()
            phase=float(m.phase/m.length)
        trail=list(self.trail)
        sampled=trail[::max(1,(len(trail)+399)//400)]
        if sampled[-1] is not trail[-1]:sampled.append(trail[-1])
        report=getattr(d,'report',None) or {}
        near=report['paths'][report['choice']] if report.get('paths') and d.speed>0 else []
        objects=[[round(float(o.x),2),round(float(o.y),2)] for o in getattr(d,'seen',()) if o.age<.25]
        return dict(x=x,y=y,yaw=float(m.yaw),distance=float(m.distance),phase=phase,
                    length=float(m.length) if m.map is not None else None,
                    gaps=len(m.map['gaps']) if m.map is not None else getattr(m,'gaps_seen',0),
                    odom_gaps=self.survey_odom.gaps if hasattr(self,'survey_odom') else 0,
                    paired=int(m.map['paired'].sum()) if m.map is not None else None,
                    crossing=getattr(m,'crossing_result',None),version=m.version,match=m.audit.get('match'),
                    stage='error' if m.failed or m.fault else 'closed' if m.map is not None else
                          'solving' if m.pending is not None else 'collect',
                    trail=np.asarray(sampled).round(3).tolist(),sections=sections,reference=reference,
                    pace=pace,near=near,objects=objects,auto=self.auto_active)

    def pause_invalid(self,why):
        if not self.auto_active:return
        from std_srvs.srv import Trigger
        if not hasattr(self,'pause'):
            self.pause=self.create_client(Trigger,'/concept/gate/pause')
            self.last_pause=-math.inf
        if time.monotonic()-self.last_pause>.25 and self.pause.service_is_ready():
            self.last_pause=time.monotonic()
            self.pause.call_async(Trigger.Request())

    def preview(self):
        while True:
            with self.ready:
                self.ready.wait_for(lambda:self.pending is not None or self.pending_map is not None or self.done)
                if self.done:
                    return
                snapshot,self.pending_map=self.pending_map,None
                item,self.pending=self.pending,None
            if snapshot is not None:
                try:self.lap_pub.publish(String(data=json.dumps(snapshot,separators=(',',':'),allow_nan=False)))
                except Exception as exc:self.error(exc)
            if item is None:continue
            stamp,frame_id,frame,d=item
            try:
                if self.input_view.get_subscription_count():
                    ok,data=cv2.imencode('.jpg',frame['bgr'],[cv2.IMWRITE_JPEG_QUALITY,85])
                    if ok:
                        image=CompressedImage()
                        image.header.stamp,image.header.frame_id=stamp,frame_id
                        image.format='jpeg';image.data=data.tobytes()
                        self.input_view.publish(image)
                image=render(frame['bgr'],d.oa_view)
                ok,b=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,82])
                if ok and not self.done:
                    msg=CompressedImage()
                    msg.header.stamp,msg.header.frame_id=stamp,frame_id
                    msg.format='jpeg'
                    msg.data=b.tobytes()
                    self.overlay.publish(msg)
            except Exception as exc:
                if not self.done and rclpy.ok():
                    self.error(exc)

    def destroy_node(self):
        with self.ready:
            self.done=True
            self.ready.notify_all()
        with self.inbox:
            self.latest_observation=None
            self.inbox.notify_all()
        if self.worker is not None:self.worker.join()
        self.thread.join(2.)
        super().destroy_node()


def main(args=None):
    cv2.setNumThreads(1)
    rclpy.init(args=args)
    node=Driver()
    executor=None
    camera=None
    try:
        if node.inline:
            from concept_yolop.node import CameraNode
            from rclpy.executors import MultiThreadedExecutor
            # 两个 ROS 节点在一个进程中。相机回调串行，独立的电机与门控进程保持原样。
            camera=node.camera=CameraNode(frame_consumer=node.on_observation)
            # The camera owns a dedicated wait set. The planner lock no
            # longer blocks wheel/IMU arrival or image dispatch.
            from rclpy.executors import SingleThreadedExecutor
            vision=SingleThreadedExecutor()
            vision.add_node(camera)
            def spin_camera():
                while rclpy.ok() and not node.done:
                    vision.spin_once(timeout_sec=.05)
            # Keep the static Torch/ROS object graph out of cyclic scans on
            # the planning thread. Newly created cycles are still collected.
            import gc,sys
            gc.collect()
            gc.freeze()
            sys.setswitchinterval(.001)
            worker=Thread(target=spin_camera,name='zed-inference',daemon=True)
            worker.start()
            executor=MultiThreadedExecutor(num_threads=2)
            executor.add_node(node)
            executor.spin()
        else:rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:executor.shutdown()
        if camera is not None:
            node.done=True
            if 'worker' in locals():worker.join()
            if 'vision' in locals():vision.shutdown()
            camera.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
