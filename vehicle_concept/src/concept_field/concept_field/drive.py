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
from .overlay import annotate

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
        self.input_view=self.create_publisher(CompressedImage,"/concept/view/input/compressed",qos)
        self.overlay=self.create_publisher(CompressedImage,VIEW_TOPIC,qos)
        self.create_subscription(String,'/concept/vehicle_state',self.on_state,1)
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
        self.done=False
        self.thread=Thread(target=self.preview,daemon=True)
        self.thread.start()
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
            self.auto_active=bool(data.get('output_enabled') and not (data.get('manual_held') or data.get('paused') or data.get('estop')))
            if data.get('settings') and (data.get('config_id','')!=self.config_id or
                    data['settings']!=json.loads(self.settings.encode())):
                from concept_control_gate.session import Settings
                from .cycle import FieldCycle
                updated=Settings(**data['settings'])
                if self.auto_active:raise ValueError('settings_changed_while_driving')
                if updated!=self.settings:
                    self.cycle=FieldCycle(updated)
                    self.speed=updated.flying
                    self.settings=updated
                self.config_id=data.get('config_id','')
            self.cycle.gate(data);self.controller=self.cycle.ctrl
        except Exception as exc:
            self.controller.response.pause()
            self.error(exc)

    def on_state(self,msg):
        with self.guard:self._state(msg)

    def _state(self,msg):
        try:
            record=json.loads(msg.data)
            self.state=record if record['sample_mode']=='independent_live' and record['valid'] is True else None
        except (KeyError,ValueError,TypeError):
            self.state=None

    def error(self,err):
        now=time.monotonic()
        if now-self.err_at>2:
            self.get_logger().error('field frame: '+str(err))
            self.err_at=now

    def on_observation(self,stamp,frame_id,profile,bgr,road,lane,det):
        # 同步读取这一次识别的 CPU 数组。推理期间继续接收轮速、陀螺和门控，规划时固定一份完整状态。
        started=time.monotonic_ns()
        ns=stamp.sec*1_000_000_000+stamp.nanosec
        frame=dict(det,bgr=bgr,road=road,lane=lane)
        tm=self.camera.frame_timing_ms
        with self.guard:
            self.process(self.get_clock().now().nanoseconds,started,ns,frame_id,profile,frame,tm)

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
        feed=None
        stamp_now=time.monotonic_ns()
        try:
            feed=motion(self.state,entry)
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
                d=self.cycle.step(ns,entry,self.state,frame['bgr'],frame['road'],frame['lane'],frame)
                if d.reason=='processing_fault':self.error(self.cycle.fault)
            if d.reason in ('geometry_unverified','camera_expired','state_unavailable','image_blank'):
                self.cycle.stop(d.reason)
            self.controller=self.cycle.ctrl
        except Exception as exc:
            self.error(exc)
            self.cycle.reset();self.controller=self.cycle.ctrl
            d=Decision('processing_fault')
        end=time.monotonic_ns()
        issued=self.get_clock().now().nanoseconds
        if not 0<=issued-ns<=260_000_000:
            d=self.cycle.stop('camera_expired')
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
        if self.profile=='C' and d.report is not None:
            d.report['observed_road']=self.controller.local.stats
            # 与同一次前向推理绑定。仅在指令发布后生成，保留原始框供会后分清识别误报和轨迹冲突。
            minimum=self.controller.objects.admission.follow_min
            d.report['person_boxes']=sorted(([float(s),list(map(float,b))]for b,k,s in zip(
                frame['boxes'],frame['labels'],frame['scores']) if int(k)==1 and float(s)>=minimum),reverse=True)
            d.report['ground_review']=self.controller.objects.review
            d.report['lateral_motion']=[[o.x,o.y,o.vy,o.age,o.hits] for o in d.seen]
        from .fast27 import NATIVE
        audit=dict(geometry_backend='native' if NATIVE else 'numpy',link='inline' if self.inline else 'dds',vision=__import__('os').environ.get('CONCEPT_VISION','B14'),version='2.19.1',controller=self.settings.controller,profile=self.profile,seq=self.count,capture_ns=ns,issued_ns=issued,
                   config_id=self.config_id,settings=json.loads(self.settings.encode()),
                   stop_evidence=d.stop_evidence() if not d.speed else None,
                   image_frame=frame_id,geometry=profile,reason=d.reason,requested=[d.speed,d.yaw],
                   observed=feed,stop_m=d.stop,reference=d.points,tracking=d.report,
                   raw_spatial_std=tm.get('raw_spatial_std'),
                   wheel_ns=(self.state or {}).get('wheel_source_ns'),gyro_ns=(self.state or {}).get('gyro_source_ns'),
                   near_margin_m=road.near_margin if road else None,
                   repaired_rows=road.repaired if road else (),
                   blocking=[[o.kind,o.x,o.y,o.age,o.score] for o in d.blockers],
                   speed_setting=self.speed,objects=[[o.kind,o.x,o.y,o.radius,o.age,o.score] for o in d.seen],
                   dt_ms=dict(input=tm.get('capture_to_image_callback'),inference=tm.get('inference'),
                              prepare=tm.get('decode_and_projection'),codec=(stamp_now-started)/1e6,
                              transfer=started/1e6-tm.get('local_send_monotonic_ms',started/1e6),
                              planning=(end-stamp_now)/1e6,request=(issued-ns)/1e6))
        self.decisions.publish(String(data=json.dumps(audit,default=lambda v:v.tolist(),separators=(',',':'),allow_nan=False)))
        if self.overlay.get_subscription_count() or self.input_view.get_subscription_count():
            with self.ready:
                self.pending=(out.header.stamp,frame_id,frame,d)
                self.ready.notify()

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
                self.ready.wait_for(lambda:self.pending is not None or self.done)
                if self.done:
                    return
                stamp,frame_id,frame,d=self.pending
                self.pending=None
            try:
                if self.input_view.get_subscription_count():
                    ok,data=cv2.imencode('.jpg',frame['bgr'],[cv2.IMWRITE_JPEG_QUALITY,85])
                    if ok:
                        image=CompressedImage()
                        image.header.stamp,image.header.frame_id=stamp,frame_id
                        image.format='jpeg';image.data=data.tobytes()
                        self.input_view.publish(image)
                image=annotate(frame,d,self.profile)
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
            executor=MultiThreadedExecutor(num_threads=2)
            executor.add_node(node)
            executor.add_node(camera)
            executor.spin()
        else:rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:executor.shutdown()
        if camera is not None:camera.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
