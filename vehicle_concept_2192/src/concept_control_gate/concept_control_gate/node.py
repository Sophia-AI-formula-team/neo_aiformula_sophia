"""Foxy adapters for the single Concept CAN command path."""
import json
from collections import Counter, deque
import math
import time

import rclpy
from can_msgs.msg import Frame
from geometry_msgs.msg import Twist, TwistStamped
from motor_controller.gate import joystick_command
from rclpy.clock import Clock, ClockType
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from .core import Gate, ZERO, ZERO_FRAME
from .speed_setting import SpeedSetting
from .limits import FieldLimits, steering
from .wheel_response import WheelResponse

CAN_OUT = '/aiformula_control/motor_controller/reference_signal'
JOY = '/aiformula_control/joy_node/joy_l2_throttle'
MOTOR_IN = '/concept/internal/motor_can'
TWIST_OUT = '/concept/internal/motor_cmd'


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def state_source_pair(data):
    """Use original ROS header nanoseconds. The old JSON format has only rounded seconds."""
    floats=(data.get('t'),data.get('gyro_t'))
    if not all(type(x) in (int,float) and math.isfinite(x) and 0<x<10**10 for x in floats):
        return None
    if 'wheel_source_ns' in data or 'gyro_source_ns' in data:
        pair=(data.get('wheel_source_ns'),data.get('gyro_source_ns'))
        if any(type(x) is not int or not 0<x<10**19 for x in pair):
            return None
        # Both representations must refer to the same clock reading. Original StateNode
        # uses sec + nanosec*1e-9. Division also accepts round-tripping recorded JSON.
        for ns,value in zip(pair,floats):
            sec,subsec=divmod(ns,1_000_000_000)
            if value not in (sec+subsec*1e-9,ns/1e9,ns*1e-9):
                return None
    else:
        pair=tuple(round(x*1e9) for x in floats)
    if data.get('sample_mode')=='independent_live':
        return pair if abs(pair[1]-pair[0])<=120_000_000 else None
    return pair if pair[1]<=pair[0] else None


def state_time_uncertainty(data,pair):
    if pair is None or 'wheel_source_ns' in data:
        return 0
    # Older senders rounded their ROS stamps to binary64 seconds and cannot
    # certify a nanosecond boundary. Reserve two floating-point spacings
    # for seconds-to-nanoseconds round trips, rounding conservatively upward.
    return math.ceil(math.ldexp(1.,math.frexp(max(data['t'],data['gyro_t']))[1]-52)*1e9)


def pair_is_fresh(pair,now_ns,reserve_ns=0):
    return (pair is not None and pair[0]+reserve_ns<=now_ns<=pair[0]+200_000_000-reserve_ns
            and pair[1]+reserve_ns<=now_ns<=pair[1]+150_000_000-reserve_ns)


class GateNode(Node):
    def __init__(self):
        super().__init__('gate', namespace='/concept')
        self.speed_setting = SpeedSetting(self, 'max_auto_speed_mps', 5.0)
        self.limit = self.speed_setting.initial
        if not self.valid_limit(self.limit):
            raise ValueError('max_auto_speed_mps must be in (0, 5]')
        self.gate = Gate()
        self.wheel_response = WheelResponse()
        self.field = FieldLimits(self.declare_parameter('field_profile','A').value,self.limit)
        self.gate.recover_gap = self.field.profile == 'C'
        self.config_id=''
        self.config_ready=True
        self.trial=None
        self.vmin_view='no_clear_view'
        self.vmin_stamp=0
        self.vmin_result=None
        self.vmin_rest=None
        self.vmin_reason=''
        self.probe=None
        if self.field.settings and self.field.settings.measure_only:
            from .floor_probe import FloorProbe
            self.probe=FloorProbe()
        self.run_mode = self.declare_parameter('run_mode','shadow').value
        if self.run_mode not in ('vehicle','replay','shadow'):
            raise ValueError('unknown run mode')
        self.create_subscription(String,'/concept/field/operator',self.operator,1)
        # Sampled by the existing status publisher; no extra CAN subscriber.
        self.drive_history=deque(maxlen=40)
        self.frame_serial=0
        self.trace = dict(last_request=None, accepted=None, can_publish=None,
                          last_invalid_state=None, pause_trigger_state=None, received=0, accepted_count=0)
        self.trace['tracking_results'] = Counter()
        self.recent_requests = deque(maxlen=16)
        self.output_edges = deque(maxlen=8)
        self.output_was_zero = None
        self.edge_number=0
        self.plan_ns = None
        self.paired_ns = None
        self.source_pair_ns = None
        self.source_uncertainty_ns = 0
        self.state_t = -math.inf
        self.state_at = -math.inf
        self.sender = self.declare_parameter('can_sender_node', '/aiformula_control/socket_can_sender').value
        self.settings = {}
        for field, parameter, default in (
                ('enable_button', 'enable_button', 6), ('enable_turbo_button', 'enable_turbo_button', 4),
                ('axis_linear', 'axis_linear.x', 1), ('axis_angular', 'axis_angular.yaw', 3),
                ('scale_linear', 'scale_linear.x', 3.5), ('scale_linear_turbo', 'scale_linear_turbo.x', 3.6),
                ('scale_angular', 'scale_angular.yaw', .7), ('scale_angular_turbo', 'scale_angular_turbo.yaw', 1.)):
            self.settings[field] = self.declare_parameter(parameter, default).value
        self.cmd = self.create_publisher(Twist, TWIST_OUT, 1)
        self.can = self.create_publisher(Frame, CAN_OUT, 1)
        # Separate best-effort observation stream. No extra reader on CAN_OUT.
        self.record_can = (self.create_publisher(Frame,'/concept/record/reference_signal',qos_profile_sensor_data)
                           if self.run_mode=='vehicle' else None)
        self.status = self.create_publisher(String, '/concept/gate/status', 1)
        self.create_subscription(String, '/concept/vehicle_state', self.vehicle_state, 1)
        self.create_subscription(TwistStamped, '/concept/auto_cmd', self.auto, 1)
        if self.field.profile!='S':
            self.create_subscription(String,'/concept/decision',self.stop_evidence,4)
        if self.declare_parameter('feedback_tracking', False).value:
            raise ValueError('field gate accepts one camera control source only')
        self.add_on_set_parameters_callback(self.parameters)
        self.create_subscription(Joy, JOY, self.joy, qos_profile_sensor_data)
        self.create_subscription(Frame, MOTOR_IN, self.motor, 1)
        self.create_subscription(Bool, '/concept/gate/estop', self.estop, 1)
        self.create_service(SetBool, '/concept/gate/enable_output', self.enable)
        self.create_service(Trigger, '/concept/gate/resume', self.resume)
        self.create_service(Trigger, '/concept/gate/pause', self.pause)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.01, self.tick, clock=self.steady)
        self.create_timer(.1, self.report, clock=self.steady)
        self.last_clock = None
        self.repeat_zero_until = -math.inf
        self.last_reported_state = None

    @staticmethod
    def valid_limit(value):
        return isinstance(value, float) and math.isfinite(value) and 0 < value <= 5.

    def parameters(self, params):
        for param in params:
            if param.name in ('field_profile','run_mode','max_auto_speed_mps','can_sender_node','use_sim_time'):
                return SetParametersResult(successful=False, reason='restart with output disabled to change field settings')
            if param.name == 'feedback_tracking':
                return SetParametersResult(successful=False, reason='Set feedback_tracking at launch')
            if param.name == 'speed_settings_directory':
                return SetParametersResult(successful=False, reason='Set speed_settings_directory at launch')
            if param.name == 'max_auto_speed_mps' and not self.valid_limit(param.value):
                return SetParametersResult(successful=False, reason='expected (0, 5] m/s')
        for param in params:
            if param.name == 'max_auto_speed_mps':
                try:
                    self.speed_setting.save(param.value)
                except (OSError, ValueError) as exc:
                    return SetParametersResult(successful=False, reason=str(exc))
                if param.value == self.limit:
                    continue
                self.limit = param.value
                self.gate.pause(self.now(), 'speed_limit_changed')
                self.stop()
        return SetParametersResult(successful=True)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish_frame(self, data):
        msg = Frame()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'can0'
        msg.id, msg.dlc, msg.data = 0x210, 8, list(data)
        self.can.publish(msg)
        self.trace['can_publish'] = dict(stamp_ns=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                                         data_hex=bytes(data).hex())
        auto = self.gate.enabled and not self.gate.paused and not self.gate.manual_held
        if self.field.profile=='C':
            self.frame_serial+=1
            self.drive_history.append((self.frame_serial,self.trace['can_publish']['stamp_ns'],bytes(data).hex(),auto))
        self.wheel_response.sent(self.trace['can_publish']['stamp_ns'], data if auto else ZERO_FRAME)
        # 软件发出时刻。只跟踪零与非零的切换，绝不把周期性重发当作新动作。
        is_zero=not any(data)
        if self.output_was_zero!=is_zero:
            self.edge_number+=1
            self.output_edges.append(dict(self.trace['can_publish'],zero=is_zero,seq=self.edge_number,
                                          manual=self.gate.manual_held,why=self.gate.reason))
            self.output_was_zero=is_zero
        if self.record_can is not None:
            try:self.record_can.publish(msg)
            except Exception as exc:self.trace['record_error']=type(exc).__name__

    def private_cmd(self, value):
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = value
        self.cmd.publish(cmd)
        accepted = self.trace['accepted']
        if (accepted is not None and accepted['first_dispatch_ns'] is None and self.gate.enabled
                and not self.gate.paused and not self.gate.manual_held
                and ((self.gate.ready and self.gate.reason == 'auto_command_received') or
                     (value == ZERO and self.gate.reason == 'zero_requested')) and value == self.gate.auto):
            accepted['first_dispatch_ns'] = self.get_clock().now().nanoseconds

    def stop(self):
        self.private_cmd(ZERO)
        self.publish_frame(ZERO_FRAME)
        if not self.gate.enabled:
            self.repeat_zero_until = time.monotonic() + .20

    def graph_ok(self):
        infos = self.get_subscriptions_info_by_topic(self.can.topic_name)
        subscribers = [s.node_namespace.rstrip('/') + '/' + s.node_name for s in infos]
        senders = [ns.rstrip('/') + '/' + name for name, ns in self.get_node_names_and_namespaces()
                   if 'socket_can_sender' in name or ns.rstrip('/') + '/' + name == self.sender]
        controllers=[s for s in subscribers if s!='/_ros2cli_rosbag2']
        required=(self.can.topic_name,MOTOR_IN,self.cmd.topic_name,'/concept/auto_cmd','/concept/decision',
                '/concept/field/operator','/concept/vehicle_state',JOY)
        forbidden=('/concept/drive/tracking_cmd',
                '/concept/internal/unused_motor_joy','/concept/internal/unused_motor_session',
                '/concept/internal/unused_motor_map_status')
        if controllers!=[self.sender] or senders!=[self.sender]:
            self.trace['graph_conflict']=dict(t=self.now(),can_readers=subscribers,senders=senders)
            return False
        for topic in required+forbidden:
            expected=int(topic in required)
            count=self.count_publishers(topic)
            if count!=expected:
                self.trace['graph_conflict']=dict(t=self.now(),topic=topic,count=count,expected=expected)
                return False
        return True

    def fault(self, reason):
        self.gate.enabled = False
        self.gate.pause(self.now(), reason)
        self.field.end()
        self.stop()

    def trial_ready(self,ns,now):
        g=self.gate
        return (self.run_mode=='vehicle' and self.probe is not None and self.config_ready
                and g.enabled and g.ready and g.paused and not g.manual_held and not g.estop
                and 0<=now-g.joy_at<=.25 and self.state_fresh()
                and self.vmin_rest is not None and now-self.vmin_rest>=.35
                and self.vmin_view=='ok' and 0<=ns-self.vmin_stamp<=260000000)

    def end_trial(self,reason):
        trial=self.trial
        if trial is None:return
        self.trial=None
        self.vmin_reason=reason
        self.vmin_result=trial.result if reason=='vmin_done' else None
        self.field.end()
        self.vmin_rest=None
        self.field.last_positive=False
        if not self.gate.manual_held and not self.gate.paused:
            self.gate.pause(self.now(),reason)
            self.stop()
        self.report()

    def operator(self,msg):
        ns=self.get_clock().now().nanoseconds
        now=time.monotonic()
        d={}
        try:
            d=json.loads(msg.data)
            event=self.field.heartbeat(d['ns'],d['pressed'],d['profile'],d['window'],ns,now)
        except (ValueError,KeyError,TypeError):
            event='invalid_panel'
        if event in ('invalid_panel','changed_panel'):
            # 只记录错误种类与时间差，避免把窗口标识或原始消息写入诊断文件。
            if not isinstance(d,dict):d={}
            source=d.get('ns')
            good=type(source) is int and 0<source<2**63
            detail=('window_changed' if event=='changed_panel' else
                    'invalid_fields' if not (good and type(d.get('pressed')) is bool
                         and isinstance(d.get('window'),str) and d['window'] and d.get('profile')==self.field.profile) else
                    'future' if source>ns else 'old' if ns-source>120_000_000 else
                    'not_increasing' if source<=self.field.panel_source else 'invalid_fields')
            self.trace['panel_rejection']=dict(received_ns=ns,why=detail,
                 age_ms=round((ns-source)/1e6,3) if good else None)
            if self.gate.enabled:
                self.fault(event)
            return
        if self.trial is not None:
            if event=='released' or not d.get('vmin') or d.get('change'):
                self.end_trial('probe_released')
            return
        if self.probe is not None and event=='press' and d.get('vmin') is True:
            from .floor_probe import VminTrial
            if self.trial_ready(ns,now) and self.graph_ok() and self.gate.resume(self.now(),time.monotonic()):
                self.trial=VminTrial(time.monotonic())
                self.vmin_result=None
                self.vmin_reason=''
                self.field.begin(time.monotonic())
                self.report()
            else:self.vmin_reason='probe_interlocked'
            return
        if self.field.profile=='C' and d.get('change'):
            self.change_settings(d['change'])
        if self.field.profile!='S':
            return
        if event=='released' and not self.gate.paused:
            self.gate.pause(self.now(),'probe_released')
            self.field.end()
            self.stop()
        if event=='press' and self.gate.enabled and self.gate.paused:
            if self.field.ready(ns,now)=='ok' and self.state_fresh() and self.graph_ok() and self.gate.resume(self.now(),now):
                self.field.begin(now)
            else:
                self.gate.pause(self.now(),'probe_interlocked')
                self.stop()

    def change_settings(self,change):
        # 仅从面板的当前心跳接收。暂停期间换配置，手柄优先级不变。
        from .session import Settings
        from .stop_window import StopWindow
        from .floor_probe import FloorProbe
        if not isinstance(change,dict) or self.gate.estop or self.gate.manual_held:return
        key=change.get('id')
        if not isinstance(key,str) or len(key)!=32 or self.config_id==key:return
        try:settings=Settings(**change['values'])
        except (KeyError,ValueError,TypeError):return
        if not self.gate.paused:
            self.gate.pause(self.now(),'operator_pause')
            self.stop()
        self.field.end()
        self.limit=self.field.limit=settings.flying
        self.field.settings=settings
        self.field.review=StopWindow(settings.lock,settings.recover)
        self.field.last_positive=False
        self.probe=FloorProbe() if settings.measure_only else None
        self.vmin_result=None
        self.vmin_reason=''
        self.vmin_stamp=0
        self.config_id=key
        self.config_ready=False
        self.report()

    def supervise(self):
        if self.trial is not None:
            why=self.trial.guard(time.monotonic(),self.field,self.gate,self.state_fresh())
            if not why and self.gate.auto_at!=-math.inf and not self.gate.auto_is_fresh(self.now(),time.monotonic()):
                why='image_timeout'
            if why:self.end_trial(why)
        if not self.gate.enabled:
            return
        active=not self.gate.paused and not self.gate.manual_held
        why=self.field.check(self.get_clock().now().nanoseconds,time.monotonic(),active)
        if self.gate.manual_held and time.monotonic()-self.gate.joy_at>.25:
            self.fault('manual_link_lost')
        elif why=='panel_timeout':
            self.fault(why)
        elif why:
            self.gate.pause(self.now(),why)
            self.field.end()
            self.stop()

    def state_gap(self, reason):
        # 只有时间间断可等；解码错误、时间倒流、手柄/急停沿用独立锁停。
        stamp = self.now()
        if self.gate.recover_gap and reason in ('wheel_timeout', 'gyro_timeout',
                                               'wheel_gyro_stamp_skew', 'vehicle_state_timeout'):
            self.gate.check_auto_time(stamp, time.monotonic())
            if not self.gate.paused:
                if self.gate.reason != 'waiting_fresh_auto':
                    self.gate.resume_stamp = max(self.gate.resume_stamp, stamp)
                self.gate.wait_for_image(stamp)
                self.field.last_positive = False
                return
        if not self.gate.paused:
            self.gate.pause(stamp, 'invalid_vehicle_state')

    def vehicle_state(self, msg):
        data = {}
        try:
            data = json.loads(msg.data)
            stamp = data['t']
            exact_pair = state_source_pair(data)
            reserve_ns = state_time_uncertainty(data,exact_pair)
            valid = (data['valid'] is True and data.get('sample_mode')=='independent_live'
                     and pair_is_fresh(exact_pair,self.get_clock().now().nanoseconds,reserve_ns))
            if valid and self.source_pair_ns and (exact_pair[0]<self.source_pair_ns[0] or exact_pair[1]<self.source_pair_ns[1]):
                valid=False
            if valid:
                self.field.measure(data)
                if max(abs(data['rightRpm']),abs(data['leftRpm']))<=2 and abs(data['gyro'])<.08:
                    if self.vmin_rest is None:self.vmin_rest=time.monotonic()
                else:self.vmin_rest=None
                if (self.trial is not None and self.gate.ready and
                        data['wheel_source_ns']*1e-9>self.gate.resume_stamp):
                    self.trial.sample(data['wheel_source_ns']*1e-9,*self.gate.sent,data['rightRpm'],data['leftRpm'])
                    self.supervise()
                if self.probe is not None and self.gate.enabled and self.gate.manual_held and self.gate.ready:
                    self.probe.push(data['wheel_source_ns']*1e-9,*self.gate.sent,data['rightRpm'],data['leftRpm'])
                # 同一轮速可能因陀螺到达再次发布。仅使用采集时间不同的新回传。
                if self.gate.enabled and not self.gate.paused and not self.gate.manual_held:
                    response = self.wheel_response
                    reason = response.measured(data['wheel_source_ns'], data['rightRpm'], data['leftRpm'])
                    if reason:
                        self.trace['wheel_fault'] = dict(reason=reason, command=self.trace['can_publish'],
                            right=data['rightRpm'], left=data['leftRpm'], wheel_ns=data['wheel_source_ns'],
                            since=list(response.first), samples=list(response.samples),
                            slow_start=response.slow_start, slow_samples=response.slow_samples)
                        self.fault(reason)
                        return
        except (KeyError, ValueError, TypeError,OverflowError):
            valid = False
        if not valid:
            self.vmin_rest=None
            if self.trial is not None:self.end_trial('vmin_feedback_gap')
            self.paired_ns = None
            received = self.get_clock().now().nanoseconds
            detail = dict(received_ns=received, reason='invalid_message')
            if isinstance(data, dict):
                detail['reason'] = data.get('reason', 'invalid_message')
                if data.get('valid') is True:
                    detail['reason'] = 'state_timestamp_invalid_at_gate'
                    if type(data.get('t')) in (int, float) and math.isfinite(data['t']):
                        detail['gate_state_age_ms'] = (received * 1e-9 - data['t']) * 1000
                    if type(data.get('gyro_t')) in (int,float) and math.isfinite(data['gyro_t']):
                        detail['gate_gyro_age_ms'] = (received * 1e-9 - data['gyro_t']) * 1000
                if isinstance(data.get('timing_ms'), dict):
                    detail['timing_ms'] = data['timing_ms']
            self.trace['last_invalid_state'] = detail
            self.state_at = -math.inf
            if not self.gate.paused:
                self.trace['pause_trigger_state'] = detail
                self.state_gap(detail['reason'])
                self.stop()
        elif self.source_pair_ns is None or exact_pair[0]>=self.source_pair_ns[0]:
            gyro_t = data.get('gyro_t')
            pair = ((round(stamp * 1e9), round(gyro_t * 1e9))
                    if type(gyro_t) in (float, int) and math.isfinite(gyro_t) else None)
            if self.source_pair_ns is None or exact_pair[0]>self.source_pair_ns[0]:
                self.source_pair_ns = exact_pair
                self.source_uncertainty_ns = reserve_ns
                self.paired_ns = pair
                self.state_t = stamp
                self.state_at = time.monotonic()
            elif self.paired_ns and exact_pair[1] > self.source_pair_ns[1]:
                # A delayed gyro can improve a previously reported wheel pair.
                # Keep the wheel's original receipt watchdog on that update.
                self.paired_ns = pair
                self.source_pair_ns = exact_pair
                self.source_uncertainty_ns = reserve_ns

    def state_fresh(self):
        now=time.monotonic()
        return (self.paired_ns is not None and self.state_at<=now<=self.state_at+.2
                and pair_is_fresh(self.source_pair_ns,self.get_clock().now().nanoseconds,self.source_uncertainty_ns))

    def joy(self, msg):
        try:
            if not all(math.isfinite(k) and abs(k)<=1.001 for k in msg.axes):
                raise ValueError('invalid joystick range')
            held, command = joystick_command(msg.axes, msg.buttons, self.settings)
        except (ValueError, TypeError, IndexError):
            self.fault('invalid_joy')
            return
        old = self.gate.manual_held
        self.gate.joy(held, command, seconds(msg.header.stamp), self.now(), time.monotonic())
        if self.field.profile=='S' and self.gate.manual_held and self.gate.enabled:
            self.fault('probe_manual_abort')
            return
        if old != self.gate.manual_held:
            self.field.end()
            self.stop()

    def stop_evidence(self,msg):
        try:
            d=json.loads(msg.data)
            if (self.config_id and not self.config_ready and d.get('config_id')==self.config_id and
                    d.get('settings')==json.loads(self.field.settings.encode())):
                self.config_ready=True
                self.field.last_positive=False
            if self.probe is not None and d.get('config_id')==self.config_id:
                self.vmin_view=(d.get('tracking') or {}).get('vmin_view','no_clear_view')
                self.vmin_stamp=d['capture_ns']
            if (d['profile']==self.field.profile and d['requested']==[0.,0.]
                    and type(d['capture_ns']) is int and d['capture_ns']>0):
                reason=d.get('stop_evidence')
                if (reason,d['reason']) not in (('weak_cone','cone_ahead'),('confirming','confirming_view'),
                                               ('transverse_paint','edge_under_body')):
                    reason='strict'
                self.field.review.note(d['capture_ns'],reason)
        except (TypeError,ValueError,KeyError):
            return

    def auto(self, msg):
        received = self.get_clock().now().nanoseconds
        header = msg.header.stamp
        speed, yaw = msg.twist.linear.x, msg.twist.angular.z
        event = dict(kind='vision', capture_ns=header.sec * 10**9 + header.nanosec, received_ns=received,
                     speed_mps=speed if math.isfinite(speed) else None,
                     yaw_rps=yaw if math.isfinite(yaw) else None)
        self.trace['received'] += 1
        event['seq'] = self.trace['received']
        self.recent_requests.append(event)
        self.trace['last_request'] = event
        if (not self.gate.paused and not self.gate.manual_held
                and not -self.limit <= msg.twist.linear.x <= self.limit):
            event['result'] = 'auto_speed_limit'
            self.gate.pause(self.now(), 'auto_speed_limit')
            self.stop()
            return
        if (not all(map(math.isfinite,(speed,yaw))) or not 0.<=speed<=self.limit or abs(yaw)>(self.field.settings.turn if self.field.settings else .6)
                or any(x!=0. for x in (msg.twist.linear.y,msg.twist.linear.z,msg.twist.angular.x,msg.twist.angular.y))
                or (0.<speed<(self.field.settings.sustain if self.field.settings else .50)) or abs(steering(speed,yaw)-yaw)>1.e-7
                or speed==0. and yaw!=0. or self.field.profile=='S' and yaw!=0.
                or msg.header.frame_id!='base_link'):
            event['result'] = 'invalid_auto_command'
            if not self.gate.paused:
                self.gate.pause(self.now(), 'invalid_auto_command')
                self.stop()
            return
        if self.probe is not None:
            if self.trial is None:
                event['result']='inactive'
                return
            if seconds(header)<=self.gate.resume_stamp:
                event['result']='before_resume_or_duplicate'
                return
            if speed!=.50 or yaw!=0.:
                event['result']='probe_blocked'
                self.end_trial('probe_blocked')
                return
            speed=self.trial.command
            event['speed_mps']=speed
        # 轮速可能在规划发出后已掉到静止。不得把维持请求临时抬成起步油门。
        if (self.field.settings and speed>0 and
              (speed<self.field.settings.floor(self.field.speed) or
               self.field.review.state(time.monotonic(),self.field.speed)=='stopping')):
            speed=yaw=0.
            event['suppressed']='stop_in_progress' if self.field.review.rest is None and self.field.review.start is not None else 'below_start_threshold'
        if not self.gate.paused and not self.state_fresh():
            self.state_gap('vehicle_state_timeout')
            event['result'] = 'no_fresh_state'
            self.stop()
            return
        self.field.observe(event['capture_ns'], speed, received, time.monotonic())
        self.supervise()
        event['result'] = self.gate.command((speed, yaw), seconds(header), self.now(), time.monotonic())
        if event['result'] == 'accepted':
            self.field.output(speed,time.monotonic(),event['capture_ns'])
            if self.field.profile=='S' and speed==0.:
                self.gate.pause(self.now(),'probe_blocked')
                self.field.end()
                self.stop()
                return
            self.plan_ns = event['capture_ns']
            self.dispatch_accepted(event)
        elif self.trial is not None:
            self.end_trial('probe_interlocked')
        elif event['result'] == 'expired_image':
            self.tick()
        elif event['result'] in ('expired_or_future','timed_out'):
            self.gate.pause(self.now(),event['result'])
            self.stop()

    def dispatch_accepted(self, event):
        self.trace['accepted_count'] += 1
        event['first_dispatch_ns'] = None
        self.trace['accepted'] = event
        # Run the same motor interlocks immediately instead of waiting for the
        # next 20 ms tick. The timer still handles timeouts and the converter.
        self.tick()

    def tracking(self, msg):
        counts = self.trace['tracking_results']
        try:
            d = json.loads(msg.data)
            base, wheel, gyro = (d[k] for k in ('capture_ns','wheel_ns','gyro_ns'))
            start_by, hold_until = d['start_by_ns'], d['hold_until_ns']
            if not all(type(v) is int and v > 0 for v in (base,wheel,gyro,start_by,hold_until)):
                raise ValueError('invalid stamps')
            speed, yaw = d['speed_mps'], d['yaw_rps']
            applied = (d['applied_speed_mps'], d['applied_yaw_rps'])
            if not all(type(v) in (int,float) and math.isfinite(v) for v in (speed,yaw,*applied)):
                raise ValueError('invalid command')
        except (ValueError, TypeError, KeyError):
            counts['malformed'] += 1
            return
        for reason, reject in (
                ('plan_replaced', base != self.plan_ns), ('different_feedback', self.paired_ns != (wheel,gyro)),
                ('vehicle_state_timeout', not self.state_fresh()), ('speed_limit', speed > self.limit),
                ('applied_command_changed', self.gate.sent != applied)):
            if reject:
                counts[reason] += 1
                return
        t = self.get_clock().now().nanoseconds
        if not t < start_by <= hold_until <= min(base+500_000_000, wheel+200_000_000):
            counts['outside_checked_interval'] += 1
            return
        result = self.gate.correction((speed,yaw), self.gate.auto_stamp, wheel, gyro, t*1e-9, time.monotonic())
        counts[result] += 1
        if result != 'accepted':
            return
        self.gate.tracking_deadline = min(self.gate.tracking_deadline, hold_until/1e9)
        self.trace['received'] += 1
        changed = (speed,yaw) != applied
        counts['changed_value' if changed else 'revalidated_same_value'] += 1
        event = dict(kind='tracking', capture_ns=base, wheel_ns=wheel, gyro_ns=gyro, received_ns=t,
                     changed_value=changed, start_by_ns=start_by, hold_until_ns=hold_until,
                     controller=d.get('controller'),
                     speed_mps=speed, yaw_rps=yaw, seq=self.trace['received'], result=result)
        self.recent_requests.append(event)
        self.trace['last_request'] = event
        self.dispatch_accepted(event)

    def motor(self, msg):
        self.supervise()
        if msg.id != 0x210 or msg.dlc != 8 or msg.is_extended or msg.is_rtr or msg.is_error:
            self.fault('invalid_motor_frame')
            return
        if self.gate.enabled and not self.graph_ok():
            self.fault('graph_conflict')
            return
        if self.gate.enabled:
            # The converter can respond after the state deadline but before our next timer tick.
            if not self.gate.paused and not self.state_fresh():
                self.state_gap('vehicle_state_timeout')
            self.publish_frame(self.gate.motor(bytes(msg.data), seconds(msg.header.stamp),
                                                self.now(), time.monotonic()))
            if not self.gate.enabled:
                self.repeat_zero_until = time.monotonic() + .20

    def tick(self):
        self.supervise()
        stamp = self.now()
        if self.last_clock is not None and stamp < self.last_clock:
            self.fault('clock_rewound')
        self.last_clock = stamp
        if self.gate.enabled and not self.graph_ok():
            self.fault('graph_conflict')
        if not self.gate.paused and not self.state_fresh():
            self.state_gap('vehicle_state_timeout')
        was_enabled = self.gate.enabled
        # Graph queries above may take longer than the first-action interval
        # that was collision-checked. Never start a late correction.
        stamp = self.now()
        pending = self.trace['accepted']
        if (pending and pending.get('start_by_ns') and pending['first_dispatch_ns'] is None
                and stamp >= pending['start_by_ns']/1e9):
            self.gate.tracking_deadline = min(self.gate.tracking_deadline, stamp)
        cmd = self.gate.tick(stamp, time.monotonic())
        self.private_cmd(cmd)
        if was_enabled and not self.gate.enabled:
            self.repeat_zero_until = time.monotonic() + .20
        if cmd == ZERO and (self.gate.enabled or time.monotonic() < self.repeat_zero_until):
            self.publish_frame(ZERO_FRAME)
        # Show changes in the applied command and interlocks on the output
        # tick. The heartbeat carries ages without publishing on every receipt.
        if self.status_key() != self.last_reported_state:
            self.report()

    def estop(self, msg):
        self.gate.emergency(msg.data, self.now())
        if msg.data:
            self.stop()

    def enable(self, request, response):
        ok = not request.data or (self.run_mode!='shadow' and self.graph_ok()
              and 0<=time.monotonic()-self.gate.joy_at<=.25
              and self.field.live(self.get_clock().now().nanoseconds,time.monotonic()) and not self.field.held)
        response.success = ok and self.gate.enable(request.data, self.now())
        self.stop()
        response.message = self.gate.reason if ok else ('shadow_only' if self.run_mode=='shadow' else 'check_panel_and_graph')
        return response

    def pause(self, _, response):
        # 手柄接管时自动驾驶本已锁定。延迟到达的软件暂停不能中断人工倒车。
        if self.gate.manual_held:
            response.success=True;response.message='manual_takeover'
            return response
        self.gate.pause(self.now(), 'operator_pause')
        self.field.end()
        self.stop()
        response.success, response.message = True, self.gate.reason
        return response

    def resume(self, _, response):
        if not self.config_ready:
            response.success=False;response.message='waiting_settings'
            return response
        if self.probe is not None:
            response.success=False;response.message='manual_measurement_only'
            return response
        reason=self.field.ready(self.get_clock().now().nanoseconds,time.monotonic(),resume_request=self.gate.paused)
        response.success = (self.field.profile!='S' and reason=='ok' and self.state_fresh()
                            and self.graph_ok() and self.gate.resume(self.now(), time.monotonic()))
        if response.success:
            self.field.begin(time.monotonic())
        response.message = self.gate.reason if response.success else 'resume_interlocked'
        if not response.success and reason!='ok':
            response.message=reason
        return response

    def status_key(self):
        g = self.gate
        return g.enabled, g.paused, g.manual_held, g.estop, g.reason, g.ready, g.sent

    def report(self):
        g = self.gate
        stamp, now = self.now(), time.monotonic()
        self.last_reported_state = self.status_key()
        mode = ('estop' if g.estop else 'disabled' if not g.enabled else 'manual'
                if g.manual_held else 'paused' if g.paused else 'auto')
        receipt_age = now-g.auto_at
        capture_age = stamp-g.auto_stamp if math.isfinite(g.auto_at) else math.inf
        self.status.publish(String(data=json.dumps(dict(output_enabled=g.enabled, paused=g.paused,
            config_id=self.config_id,config_ready=self.config_ready,
            settings=json.loads(self.field.settings.encode()) if self.field.settings else None,
            drive_history=list(self.drive_history),clock_trace=dict(self.trace, recent_requests=list(self.recent_requests),edges=list(self.output_edges)),
            manual_held=g.manual_held, estop=g.estop, mode=mode, reason=g.reason,
            vmin_active=self.trial is not None,vmin_reason=self.vmin_reason,
            vmin_view=self.vmin_view,vmin_ready=self.trial_ready(int(stamp*1e9),now),
            vmin_result=self.vmin_result,vmin_stopped=self.vmin_rest is not None and now-self.vmin_rest>=.35 and self.state_fresh(),
            floor_probe=None if self.probe is None else dict(start=self.probe.start,sustain=self.probe.sustain,text=self.probe.text()),
            stop_state=self.field.review.state(now,self.field.speed),
            stop_elapsed=0. if self.field.review.start is None else now-self.field.review.start,
            field=self.field.profile, run_mode=self.run_mode, travel_m=self.field.distance,
            heading_rad=self.field.heading, state_fresh=self.state_fresh(), joy_fresh=now-g.joy_at<=.25,
            resting=abs(self.field.speed)<=.12 and abs(self.field.rate)<=.12,
            view_ready=self.field.ready(self.get_clock().now().nanoseconds,now,resume_request=g.paused),
            probe_elapsed_s=now-self.field.start if self.field.start is not None else None,
            t=stamp, max_auto_speed_mps=self.limit, linear_mps=g.sent[0], yaw_rps=g.sent[1],
            manual_yaw_limit_rps=max(abs(self.settings['scale_angular']), abs(self.settings['scale_angular_turbo'])),
            converter_ready=g.ready,
            auto_capture_age_s=capture_age if math.isfinite(capture_age) else None,
            auto_receipt_age_s=receipt_age if math.isfinite(receipt_age) else None,
            auto_fresh=not g.paused and g.auto_is_fresh(stamp, now)))))


def main(args=None):
    rclpy.init(args=args)
    node = GateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
