"""On-site dashboard. The UI event loop itself renews the operator heartbeat."""
from collections import deque
import json, math, os, signal, sys, time, uuid
from pathlib import Path

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,QoSReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .audit import Audit
from concept_control_gate.session import Settings
from .options import Options
from .recorder import BagRecorder,CAMERA_TOPIC

FIELD_HOME = Path(os.environ.get('CONCEPT_FIELD_HOME', str(Path.home()/'concept-field')))


WHY={
'vmin_done':'Vmin 已测得，松开按钮并等车停稳',
'vmin_probe':'Vmin 直行测量中',
'vmin_feedback_gap':'轮速中断，测量已停止',
'vmin_asymmetric':'单轮持续未起转，测量已停止',
'vmin_stall':'降档后未能保持转动，未保存',
'probe_time':'测量超时','probe_distance':'达到测量行程上限','probe_yaw':'偏航超限',

'manual_measurement_only':'手柄测量中','waiting_settings':'正在同步设置',
'invalid_panel':'面板心跳无效，已关输出','changed_panel':'窗口来源变更，已关输出',
'panel_timeout':'面板失联，已关输出','wheel_gyro_stamp_skew':'轮速和陀螺时间差过大',
'manual_link_lost':'手柄连接中断，输出已关','no_wheel_response':'已下发，车轮未响应',
'right_wheel_unresponsive':'右轮无响应，已关输出','left_wheel_unresponsive':'左轮无响应，已关输出',
'weak_drive_response':'持续慢滚，已关输出',
'missing_info':'等待相机内参 CameraInfo','camera_mismatch':'相机分辨率、编号或内参不符',
'vision_error':'识别异常，请检查终端','old_camera':'相机图像到达时已过期','future_camera':'相机时钟超前',
'missing_state':'等待轮速和陀螺',
'startup':'等待操作','operator_pause':'操作员已暂停','output_enabled':'已使能，等待启动',
'output_disabled':'已禁用输出','disabled':'输出已关','manual_takeover':'手柄已接管',
'manual_released':'手柄已松开，等待手动恢复','auto_timeout':'新指令中断','image_timeout':'图像已过期','waiting_fresh_auto':'暂时停驶，等待新画面和车况',
'gate_timeout':'控制门失联','moving_backwards':'车轮仍在反转','high_yaw_rate':'横摆过快',
'manual':'手柄接管','waiting_new_auto':'等待启动后的新画面','auto_command_received':'已接收',
'zero_requested':'已请求停车','blocked_view':'通道受阻，清空后点继续','probe_released':'已松开，本次结束',
'probe_distance':'本次达到距离上限','probe_time':'本次达到时间上限','probe_yaw':'车辆偏航，已停止',
'probe_speed':'轮速超限','probe_interlocked':'未满足起步条件，松开重试','no_new_start':'没有新的起步指令',
'probe_blocked':'通道受阻，本次结束','probe_manual_abort':'手柄介入，短测已取消',
'ok':'当前可通行','no_clear_view':'暂不能启动，检查画面和路况','resume_interlocked':'未满足启动条件',
'check_panel_and_graph':'检查手柄、控制链及重复节点',
'graph_conflict':'设备或话题冲突','joy_timeout':'手柄失联','motor_timeout':'电机转换器失联',
'vehicle_state_timeout':'轮速或陀螺过期','invalid_vehicle_state':'轮速或陀螺无效','state_unavailable':'车况不可用',
'confirming_view':'等待第二帧确认','camera_expired':'图像延迟超限','image_blank':'画面空白',
'geometry_unverified':'相机参数不符','processing_fault':'计算失败，请停机检查',
'verge_ahead':'前方是绿色路肩','narrow_passage':'可见车道过窄','edge_under_body':'车身接近边界','path_hits_edge':'预计驶出通道','edge_ahead':'近处路缘过近',
'no_route':'当前无可行路线','route_occupied':'可见路线有障碍','no_lane_support':'缺少标线支持','no_near_road':'车前无连续路面','road_too_short':'前方可见路面太短',
'short_stopping_view':'可见距离不足','over_speed':'实测轮速超过测试上限','cone_ahead':'前方有疑似锥桶',
'vehicle_ahead':'行车带有疑似车辆','person_ahead':'行车带有疑似行人','estop':'紧急停止',
'wheel_timeout':'轮速过期','gyro_timeout':'陀螺过期','wheel_gyro_stamp_skew':'轮速与陀螺相差过大',
'probe_not_resting':'需先停稳并按住','probe_speed_limit':'短测速度过高','shadow_only':'只观察，不能使能',
}
DARK='#0c1926'
MINT='#5fefc4'
LIGHT='#eaf3ff'
RED='#ff7c72'
GOLD='#ffce73'
MUTED='#9db1c7'
PROFILES={'C':'神经选路 + 在线试车','A':'短前视跟踪','B':'原车三点 LYA','S':'无车道短直行'}
BUTTONS={'enable':'开启输出','pause':'暂停自动','go':'启动 / 继续','stop':'关闭输出','hold':'按住试走，松手停',
         'rec':'开始录包'}


def label(text='',size=14,color=LIGHT,bold=False):
    w=W.QLabel(text)
    w.setStyleSheet('font-size:%dpx;color:%s;font-weight:%d;background:transparent;'%(size,color,650 if bold else 400))
    return w


def tone(w,color):
    w.setStyleSheet(w.styleSheet().split('color:')[0]+'color:'+color+';font-weight:600;background:transparent;')


def frame():
    box=W.QFrame()
    box.setObjectName('card')
    layout=W.QVBoxLayout(box)
    layout.setContentsMargins(13,9,13,9)
    layout.setSpacing(4)
    return box,layout


def row(gap=10):
    w=W.QHBoxLayout()
    w.setSpacing(gap)
    return w


def fmt(v,suffix):
    return '–' if v is None or not math.isfinite(v) else ('%.0f'%v)+suffix


class DisplayTrack:
    """Independent dead reckoning for display only. Never publish this pose."""
    def __init__(self):
        self.trail=deque(maxlen=3000)
        self.rows=deque(maxlen=1200)
        self.poses=deque(maxlen=60)
        self.last=self.segment=0
        self.x=self.y=self.h=self.dist=0.
        self.prev=None
        self.broken=True

    def motion(self,s,auto):
        if not s.get('valid'):
            self.broken=True
            return
        t=s['wheel_source_ns']
        if t<=self.last:return
        dt=(t-self.last)*1e-9
        self.last=t
        if abs(s['gyro_source_ns']-t)>150000000:
            self.broken=True
            return
        if self.broken or dt>.2:
            self.segment+=1
            self.broken=False
            dt=0.
        ds=(s['leftRpm']+s['rightRpm'])*math.pi*.127/60*dt
        dh=s['gyro']*dt
        self.x+=ds*math.cos(self.h+dh/2)
        self.y+=ds*math.sin(self.h+dh/2)
        self.h+=dh
        self.dist+=abs(ds)
        self.poses.append((t,self.x,self.y,self.h,self.dist,self.segment))
        if not self.trail or self.trail[-1][3]!=self.segment or math.hypot(self.x-self.trail[-1][0],self.y-self.trail[-1][1])>.22:
            self.trail.append([self.x,self.y,auto,self.segment])

    def plan(self,d):
        road=(d.get('tracking') or {}).get('observed_road') or {}
        stamp=d.get('capture_ns')
        if not self.poses or not stamp or not road.get('fit') or road.get('history'):return
        t,x,y,h,dist,seg=min(self.poses,key=lambda row:abs(stamp-row[0]))
        if abs(t-stamp)>100000000 or (self.prev and dist-self.prev[0]<.4):return
        adj=road.get('adjacent') or {}
        pair=adj.get('age',1)<.35 and adj.get('observed_m',0)>2 and len(adj.get('width',[]))==2
        r,l=adj['width'] if pair else [float(road.get('width') or 0)/2]*2
        c,b=road['fit'][:2]
        if not (0<r<10 and 0<l<10 and abs(c)<8 and math.isfinite(b)):return
        a=h+math.atan(b)
        cx=x-c*math.sin(h);cy=y+c*math.cos(h)
        join=bool(self.prev and self.prev[1:]==(seg,pair) and dist-self.prev[0]<1.6
                  and math.hypot(cx-self.rows[-1][0],cy-self.rows[-1][1])<2)
        self.rows.append([cx,cy,-math.sin(a),math.cos(a),r,l,join])
        self.prev=(dist,seg,pair)

    def compose(self,data):
        if not self.trail or data.get('reference') or data.get('stage') not in ('collect','solving'):return data
        return dict(data,x=self.x,y=self.y,yaw=self.h,trail=list(self.trail),sections=list(self.rows),
                    estimate=self.dist,disconnected=self.broken or self.segment>1)


class LapView(W.QWidget):
    def __init__(self):
        super().__init__()
        self.data={}
        self.updated=-math.inf
        self.expire=C.QTimer(self)
        self.expire.timeout.connect(self.check_age)
        self.expire.start(250)
        self.setMinimumWidth(170)
        self.setSizePolicy(W.QSizePolicy.Ignored,W.QSizePolicy.Ignored)
        self.setToolTip('蓝色自动 · 橙色手柄/暂停 · 灰色分隔线 · 绿色闭环参考。单击保存 PNG')
    def check_age(self):
        if self.data and .55<time.monotonic()-self.updated<1.5:self.update()
    def mousePressEvent(self,event):
        if event.button()==C.Qt.LeftButton and self.data:self.save_map()
    def save_map(self):
        try:
            directory=FIELD_HOME/'maps'
            directory.mkdir(parents=True,exist_ok=True)
            file=directory/time.strftime('lap-%Y%m%d-%H%M%S.png')
            if self.grab().save(str(file)):
                W.QToolTip.showText(self.mapToGlobal(self.rect().center()),str(file),self)
        except OSError:pass
    def paintEvent(self,event):
        p=G.QPainter(self)
        p.setRenderHint(G.QPainter.Antialiasing)
        w,h=self.width(),self.height()
        p.fillRect(self.rect(),G.QColor('#091420'))
        p.setFont(G.QFont('Sans',9))
        p.setPen(G.QColor('#e3f1ff'))
        p.drawText(9,19,'累计赛道  ·  点击保存')
        d=self.data
        if not d or h<105:
            p.end();return
        status={'collect':'采集中','solving':'闭环求解','closed':'已闭合','error':'建图异常'}.get(d['stage'],'待定')
        fresh=time.monotonic()-self.updated<.55
        if not fresh:status='画面暂停'
        p.drawText(9,38,'%s  建图 %.1f m'%(status,d['distance']))
        if 'estimate' in d:
            p.drawText(9,55,'轮迹估计 %.1f m  %s'%(d['estimate'],'有断点' if d['disconnected'] else ''))
        if d.get('reference') and d.get('paired') is not None:
            p.drawText(9,55,'双车道观测 %d / %d  ·  空白处无参考'%(d['paired'],len(d['reference'])))
        rows=d['sections'];ref=d['reference']
        yaw=d['yaw'];co=math.cos(yaw);si=math.sin(yaw)
        def world(z):return [d['x']+co*z[0]-si*z[1],d['y']+si*z[0]+co*z[1]]
        near=list(map(world,d['near'])) if fresh else []
        left=[[x+u*l,y+v*l] for x,y,u,v,r,l,k in rows]
        right=[[x-u*r,y-v*r] for x,y,u,v,r,l,k in rows]
        pts=d['trail']+left+right+ref+near+[[d['x'],d['y']]]
        x,y=[a[0] for a in pts],[a[1] for a in pts]
        minx,maxx,miny,maxy=min(x),max(x),min(y),max(y)
        bottom=85 if ref and h>240 else 53
        scale=min(max(1,h-84-bottom)/max(5.,maxx-minx),(w-28)/max(5.,maxy-miny))
        def point(a):
            return C.QPointF(w*.5+scale*((maxy+miny)*.5-a[1]),(h+60-bottom)*.5+scale*((maxx+minx)*.5-a[0]))
        def pen(c,size):p.setPen(G.QPen(G.QColor(c),size))
        def path(line,c,size):
            if len(line)>1:
                pen(c,size);p.drawPolyline(G.QPolygonF([point(a) for a in line]))
        def arrow(a,b,c,size):
            u,v=point(a),point(b)
            if u==v:return
            p.save();p.translate(v)
            p.rotate(math.degrees(math.atan2(v.y()-u.y(),v.x()-u.x())))
            pen(c,1.5)
            p.drawPolyline(G.QPolygonF([C.QPointF(-size,-size*.6),C.QPointF(0,0),C.QPointF(-size,size*.6)]))
            p.restore()
        # Fill only consecutive supported cross sections, in metres.
        for i in range(0 if ref else 1,len(rows)):
            if not rows[i][6] or (ref and not rows[i-1][6]):continue
            for edge,color in ((left,'#184659'),(right,'#193754')):
                p.setBrush(G.QColor(color));pen(color,1.)
                p.drawPolygon(G.QPolygonF([point(t) for t in (rows[i-1],edge[i-1],edge[i],rows[i])]))
            pen('#829dab',.9);p.drawLine(point(rows[i-1]),point(rows[i]))
        p.setBrush(C.Qt.NoBrush)
        for a,b in zip(d['trail'],d['trail'][1:]):
            if len(b)>3 and a[3]!=b[3]:continue
            pen('#64bdff' if b[2] else '#ffb356',2.3)
            p.drawLine(point(a),point(b))
        if ref:
            for i in range(len(ref)):
                if rows[i][6] and rows[i-1][6]:
                    path([ref[i-1],ref[i]],'#65e6a9',2.1)
                    if i%max(1,len(ref)//7)==0:arrow(ref[i-1],ref[i],'#65e6a9',4)
        if near:
            path(near,'#ff82dc',2.6)
            if len(near)>1:arrow(near[-2],near[-1],'#ff82dc',5)
        if fresh:
            pen('#ff7467',2.6)
            for z in d['objects']:p.drawPoint(point(world(z)))
        pen('#ffffff',1.5)
        if d['trail']:p.drawEllipse(point(d['trail'][0]),3.,3.)
        p.save();p.translate(point((d['x'],d['y'])));p.rotate(-math.degrees(yaw))
        p.setBrush(G.QColor('#55dcbd' if fresh else '#728396'))
        p.drawPolygon(G.QPolygonF([C.QPointF(0,-8),C.QPointF(-5,6),C.QPointF(0,3),C.QPointF(5,6)]))
        p.restore()
        if ref and h>240 and d['pace']:
            pace=d['pace'];peak=max(.01,max(pace))
            def loc(i,v):return C.QPointF(9+(w-18)*i/len(pace),h-53-18*v/peak)
            pen('#65e6a9',1.4);p.drawPolyline(G.QPolygonF([loc(i,v) for i,v in enumerate(pace)]))
            j=int(d['phase']*len(pace))%len(pace)
            pen('#ffffff',2.);p.drawLine(loc(j,0),loc(j,peak))
            p.drawText(8,h-76,'整圈规划 %.1f m  %.2f m/s'%(d['length'],pace[j]))
        pen('#dcedfc',1)
        p.drawText(8,h-36,'蓝 自动 / 橙 手动·暂停')
        p.drawText(8,h-20,'绿 整圈 / 粉 选线 / 灰 道路')
        p.drawText(8,h-5,('匹配 %.0f%%'%(100*d['match']) if fresh and d.get('match') is not None else '等待匹配')+'  建图缺段 %d'%d['gaps'])
        p.end()


class FieldPanel(W.QWidget):
    def __init__(self,node):
        super().__init__()
        self.node=node
        self.profile=node.declare_parameter('field_profile','A').value
        self.mode=node.declare_parameter('run_mode','shadow').value
        self.speed=node.declare_parameter('target_speed_mps',1.).value
        self.audit=Audit(self.profile,self.mode,self.speed)
        self.rec=BagRecorder()
        self.ident=uuid.uuid4().hex
        self.settings=Settings.read(self.speed)
        self.pending_settings=None
        self.status={}
        self.state={}
        self.decision={}
        self.vision={}
        self.vision_at=-math.inf
        self.history=deque(maxlen=96)
        self.current_jpeg=None
        self.image_at=self.gate_at=self.decision_at=self.state_at=-math.inf
        self.requests=[]
        self.notification=''
        self.until=0.
        self.held=False
        self.painted=None
        self.last_beat=0.
        self.last_paint=0.
        self.closed=False
        self.operator=node.create_publisher(String,'/concept/field/operator',1)
        self.enable=node.create_client(SetBool,'/concept/gate/enable_output')
        self.resume=node.create_client(Trigger,'/concept/gate/resume')
        self.pause=node.create_client(Trigger,'/concept/gate/pause')
        node.create_subscription(String,'/concept/gate/status',self.gate,8)
        node.create_subscription(String,'/concept/vehicle_state',self.motion,2)
        node.create_subscription(String,'/concept/decision',self.plan,4)
        node.create_subscription(String,'/concept/field/vision_status',self.vision_status,3)
        node.create_subscription(String,'/concept/view/lap_map',self.map_update,QoSProfile(depth=1,reliability=QoSReliabilityPolicy.BEST_EFFORT))
        node.create_subscription(CompressedImage,CAMERA_TOPIC,self.image,QoSProfile(depth=1,reliability=QoSReliabilityPolicy.BEST_EFFORT))
        self.design()
        self.timer=C.QTimer(self)
        self.timer.setTimerType(C.Qt.PreciseTimer)
        self.timer.timeout.connect(self.pump)
        self.timer.start(8)

    def design(self):
        self.setWindowTitle('Concept + Opti OA   /   2.19.2     '+self.profile+'   '+PROFILES[self.profile])
        self.setMinimumSize(900,520)
        bounds=W.QApplication.primaryScreen().availableGeometry()
        self.resize(min(1180,bounds.width()),min(680,bounds.height()-32))
        self.setStyleSheet('''
            QWidget{background:#0c1926;color:#eaf3ff;font-family:"Noto Sans CJK SC","Noto Sans CJK JP","DejaVu Sans";}
            QFrame#card{background:#142539;border:1px solid #22384d;border-radius:13px;}
            QPushButton{padding:8px 12px;font-size:15px;font-weight:600;min-height:28px;background:#203b53;
                        color:#f6fbff;border:1px solid #3a536b;border-radius:9px;}
            QPushButton:hover{border-color:#86b7de;background:#315673;}
            QPushButton:pressed{background:#41759a;}
            QPushButton#go,QPushButton#hold{background:#3ce0b2;color:#05251f;border-color:#3ce0b2;}
            QPushButton#hold:pressed{background:#fff0b1;color:#102235;}
            QPushButton#stop{background:#ae3439;border-color:#fb716e;color:white;}
            QPushButton:disabled,QPushButton#go:disabled,QPushButton#hold:disabled{background:#182a3c;color:#687e93;border-color:#20394c;}
        ''')
        root=W.QVBoxLayout(self)
        root.setContentsMargins(14,10,14,12)
        root.setSpacing(9)
        top=row(9)
        top.addWidget(label('CONCEPT   2.19.2',18,MINT,True))
        self.phase=label('',14,MUTED,True)
        top.addWidget(self.phase)
        top.addStretch()
        self.select={}
        for key,title in [('direct','直接控制'),('lya','备用 LYA')]:
            b=W.QPushButton(title)
            b.setCheckable(True)
            b.setFocusPolicy(C.Qt.NoFocus)
            b.setToolTip('切换会暂停自动驾驶，录包和识别继续')
            b.clicked.connect(lambda checked=False,k=key:self.switch_to(k))
            b.setStyleSheet('QPushButton:checked{background:#15463f;border:1px solid #55d9b6;color:#75f2d0}')
            self.select[key]=b
            top.addWidget(b)
        self.override_btn=W.QPushButton('手动 Vmin')
        self.override_btn.setFocusPolicy(C.Qt.NoFocus)
        self.override_btn.setToolTip('手动设置避开电机死区的前进请求下限。不会启动车辆。')
        self.override_btn.clicked.connect(self.override_vmin)
        top.addWidget(self.override_btn)
        self.tune=W.QPushButton('调参')
        self.tune.setFocusPolicy(C.Qt.NoFocus)
        self.tune.clicked.connect(self.options)
        top.addWidget(self.tune)
        self.update_config()
        root.addLayout(top)
        body=row(14)
        base,view=frame()
        view.setContentsMargins(10,10,10,12)
        self.camera=label('等待相机  ·  检查 ZED 与 CameraInfo',16,MUTED)
        self.camera.setAlignment(C.Qt.AlignCenter)
        self.camera.setSizePolicy(W.QSizePolicy.Ignored,W.QSizePolicy.Ignored)
        self.camera.setStyleSheet('background:#091420;color:#9db1c7;border-radius:8px;font-size:16px;')
        views=W.QSplitter(C.Qt.Horizontal)
        views.setChildrenCollapsible(False)
        views.setHandleWidth(7)
        views.addWidget(self.camera)
        self.display_track=DisplayTrack()
        self.lap_view=LapView()
        views.addWidget(self.lap_view)
        views.setSizes([440,335])
        view.addWidget(views,1)
        leg=row()
        leg.addWidget(label('蓝色  当前车道',13,'#80beff'))
        leg.addWidget(label('橙色  标线',13,'#ffbb67'))
        leg.addWidget(label('浅蓝  可行路线',13,LIGHT))
        leg.addWidget(label('绿线  选中路线',13,MINT))
        leg.addStretch()
        self.live=label('无图像',13,GOLD,True)
        leg.addWidget(self.live)
        view.addLayout(leg)
        body.addWidget(base,7)
        side=W.QVBoxLayout()
        side.setSpacing(7)
        state,v=frame()
        self.authority=label('等待控制门',14,MUTED,True)
        self.word=label('等待连接',29,RED,True)
        self.word.setAlignment(C.Qt.AlignCenter)
        self.word.setMinimumHeight(54)
        self.why=label('等待状态',14,LIGHT)
        self.why.setWordWrap(True)
        v.addWidget(self.authority)
        v.addWidget(self.word)
        v.addWidget(self.why)
        self.request=label('规划请求   –',14,MUTED)
        v.addWidget(self.request)
        for line in (self.request,self.authority,self.why):
            line.setWordWrap(True)
            line.setSizePolicy(W.QSizePolicy.Ignored,W.QSizePolicy.Preferred)
        state.setMinimumWidth(284)
        side.addWidget(state)
        metrics,v=frame()
        self.metric_rows={}
        self.metrics_layout=v
        self.data={}
        for k,text in [('sent','输出 v / ω'),('motor','目标 右 / 左'),('wheel','实测 右 / 左'),('gyro','陀螺实测'),('fps','新决策频率'),
                       ('age','图像到请求'),('infer','识别 / 规划'),('source','轮速 / 陀螺延迟')]:
            a=row()
            title=label(text,14,MUTED)
            a.addWidget(title)
            a.addStretch()
            self.data[k]=label('–',15,LIGHT,True)
            a.addWidget(self.data[k])
            self.metric_rows[k]=(title,self.data[k])
            v.addLayout(a)
        self.more=W.QPushButton('详细数据')
        self.more.setCheckable(True)
        self.more.setFocusPolicy(C.Qt.NoFocus)
        self.more.clicked.connect(self.reflow)
        self.more.setStyleSheet('font-size:13px;min-height:16px;padding:3px')
        v.addWidget(self.more)
        side.addWidget(metrics,1)
        bottom,v=frame()
        self.checks=label('手柄  –    车况  –',14,LIGHT,True)
        self.detail=label('',13,MUTED)
        self.detail.setWordWrap(True)
        self.detail.setSizePolicy(W.QSizePolicy.Ignored,W.QSizePolicy.Preferred)
        v.addWidget(self.checks)
        v.addWidget(self.detail)
        side.addWidget(bottom)
        body.addLayout(side,3)
        root.addLayout(body,1)
        status=row()
        self.note=label('',14,GOLD)
        self.note.setWordWrap(True)
        self.note.setSizePolicy(W.QSizePolicy.Ignored,W.QSizePolicy.Preferred)
        self.recinfo=label('',13,MUTED)
        status.addWidget(self.note,1)
        status.addWidget(self.recinfo)
        root.addLayout(status)
        buttons=row(8)
        self.buttons={}
        for k in ('enable','hold' if self.profile=='S' else 'go','pause','stop','rec'):
            b=W.QPushButton(BUTTONS[k])
            self.buttons[k]=b
            b.setObjectName(k)
            b.setAutoRepeat(False)
            b.setFocusPolicy(C.Qt.NoFocus)
            if k=='hold':
                b.pressed.connect(self.press)
                b.released.connect(self.release)
            else:
                b.clicked.connect(lambda checked=False,key=k:self.action(key))
            buttons.addWidget(b,1)
        if self.profile=='C':
            b=W.QPushButton('按住测 Vmin')
            b.setObjectName('hold')
            b.setAutoRepeat(False)
            b.setFocusPolicy(C.Qt.NoFocus)
            b.pressed.connect(self.press)
            b.released.connect(self.release)
            self.buttons['hold']=b
            buttons.insertWidget(1,b,1)
            b.hide()
        self.buttons['stop'].setShortcut('Esc')
        root.addLayout(buttons)
        self.render()

    def resizeEvent(self,event):
        super().resizeEvent(event)
        if hasattr(self,'more'):self.reflow()

    def reflow(self):
        compact=self.height()<655
        self.more.setVisible(compact)
        detail=self.more.isChecked()
        self.more.setText('返回车况' if detail else '延迟与陀螺')
        self.metrics_layout.setSpacing(1 if compact else 4)
        for key,items in self.metric_rows.items():
            show=not compact or ((key in ('fps','source','infer','gyro'))==detail)
            for item in items:item.setVisible(show)
        self.word.setMinimumHeight(40 if compact else 54)

    def gate(self,msg):
        self.status=json.loads(msg.data)
        self.gate_at=time.monotonic()
        self.audit.gate(self.status)
        self.sync_config()
        probe=self.status.get('floor_probe')
        pair=self.status.get('vmin_result')
        if (pair and probe and self.mode=='vehicle' and self.settings.measure_only and
                self.status.get('vmin_stopped') and self.status.get('paused') and
                not self.held and not self.pending_settings and not self.status.get('manual_held')
                and not self.status.get('estop') and not self.status.get('vmin_active')):
            from dataclasses import replace
            if self.configure(replace(self.settings,start=pair[0],sustain=pair[1],measure_only=False)):
                self.audit.write('vmin_result',dict(start=pair[0],sustain=pair[1]))
                probe=dict(start=pair[0],sustain=pair[1])
        if probe and (probe.get('start') and probe.get('sustain')) and self.mode=='vehicle':
            pair=probe['start'],probe['sustain']
            if getattr(self,'measured',None)!=pair:
                from pathlib import Path
                path=FIELD_HOME/'measured219.json'
                try:
                    path.parent.mkdir(parents=True,exist_ok=True)
                    tmp=path.with_suffix('.tmp')
                    tmp.write_text(json.dumps(dict(start=pair[0],sustain=pair[1],t=self.status['t'])),encoding='utf8')
                    tmp.replace(path)
                    self.measured=pair
                except OSError:self.notification='下限写入失败，请照面板手动抄录'

    def motion(self,msg):
        s=json.loads(msg.data)
        s.pop('capture_measurements',None)
        self.state=s
        self.display_track.motion(s,self.status.get("mode")=="auto")
        self.state_at=time.monotonic()
        self.audit.write('state',s)

    def map_update(self,msg):
        previous=self.lap_view.data.get('version',0)
        data=json.loads(msg.data)
        self.lap_view.data=self.display_track.compose(data)
        self.lap_view.updated=time.monotonic()
        self.lap_view.update()
        if previous<data['version']:
            C.QTimer.singleShot(0,self.lap_view.save_map)
        self.audit.write('lap_map',data)

    def plan(self,msg):
        self.decision=json.loads(msg.data)
        self.display_track.plan(self.decision)
        self.decision_at=time.monotonic()
        self.history.append(self.decision_at)
        self.audit.write('plan',self.decision)

    def image(self,msg):
        self.current_jpeg=bytes(msg.data)
        self.image_at=time.monotonic()

    def vision_status(self,msg):
        self.vision=json.loads(msg.data)
        self.vision_at=time.monotonic()
        self.audit.write('vision',self.vision)

    def pump(self):
        if self.closed:
            return
        if not rclpy.ok():
            self.close()
            return
        now=time.monotonic()
        if self.held and (not self.isActiveWindow() or not self.buttons['hold'].isDown() or
                          not W.QApplication.mouseButtons() & C.Qt.LeftButton):
            self.release()
        if now-self.last_beat>=.030:
            self.heartbeat()
        deadline=time.monotonic()+.004
        for _ in range(14):
            rclpy.spin_once(self.node,timeout_sec=0.)
            if time.monotonic()>deadline:
                break
        for key,f,t in self.requests[:]:
            if f.done() or now>t:
                self.requests.remove((key,f,t))
                result=f.result() if f.done() and not f.exception() else None
                ok=bool(result and result.success)
                detail=result.message if result else '未收到确认，请检查控制门'
                self.audit.write('service',dict(button=key,ok=ok,reason=detail))
                self.notify(BUTTONS[key]+'  ·  '+(WHY.get(detail,detail) if not ok else '已确认'))
        if now-self.last_paint>=.05:
            self.last_paint=now
            self.render()

    def heartbeat(self):
        self.last_beat=time.monotonic()
        self.operator.publish(String(data=json.dumps(dict(window=self.ident,profile=self.profile,pressed=self.held,vmin=self.held and self.profile=='C',change=self.pending_settings,
                                                         ns=self.node.get_clock().now().nanoseconds))))

    def notify(self,text):
        self.notification=text
        self.until=time.monotonic()+2.6

    def action(self,key):
        if key=='rec':
            s=self.rec.status()
            if s.state in ('idle','saved','partial','error'):
                self.rec.start()
            elif s.state=='recording':
                self.rec.stop()
            return
        if self.held:
            self.release()
        self.audit.write('button',key)
        if key in ('enable','stop'):
            client,req=self.enable,SetBool.Request()
            req.data=key=='enable'
        else:
            client,req=(self.resume if key=='go' else self.pause),Trigger.Request()
        if client.service_is_ready():
            self.requests.append((key,client.call_async(req),time.monotonic()+1.))
        else:
            self.notify('控制门未连接，请检查急停和终端')

    def press(self):
        if self.mode=='shadow' or not self.isActiveWindow() or not W.QApplication.mouseButtons() & C.Qt.LeftButton:
            return
        self.held=True
        self.heartbeat()
        self.audit.write('button','press')

    def release(self):
        if self.held:
            self.held=False
            self.heartbeat()
            self.audit.write('button','release')

    def changeEvent(self,event):
        if event.type()==C.QEvent.ActivationChange and not self.isActiveWindow() and getattr(self,'held',False):
            self.release()
        super().changeEvent(event)

    def update_config(self):
        for key,b in self.select.items():b.setChecked(key==self.settings.controller)
        self.override_btn.setText('手动 Vmin' if self.settings.measure_only else
            ('Vmin %.2f'%self.settings.start if self.settings.start==self.settings.sustain else
             'Vmin %.2f/%.2f'%(self.settings.start,self.settings.sustain)))
        self.phase.setText('首圈 %.2f   /   飞驰 %.2f m/s'%(self.settings.first,self.settings.flying))
    def switch_to(self,k):
        from dataclasses import replace
        self.update_config()
        if k!=self.settings.controller:self.configure(replace(self.settings,controller=k))
    def override_vmin(self):
        from dataclasses import replace
        original=self.settings
        value,ok=W.QInputDialog.getDouble(self,'手动 Vmin',
            '前进请求下限 (m/s) · 同时设置起步和维持值。\n应用后自动驾驶保持暂停，零速停车不变。',
            original.start,0.,original.first,2)
        if not ok:return
        if value<=0:
            self.notify('Vmin 必须大于零')
            return
        g=self.status
        if (self.settings!=original or self.held or g.get('vmin_active') or not g.get('paused')
                or g.get('manual_held') or not g.get('vmin_stopped') or self.requests):
            self.notify('请等车停稳，松开手柄和测量按钮后重试')
            return
        cfg=replace(original,start=value,sustain=value,measure_only=False)
        if self.configure(cfg):
            self.audit.write('vmin_manual_request',dict(start=value,sustain=value))
        else:self.notify('Vmin 未应用，请检查控制门')

    def options(self):
        dlg=Options(self,self.settings)
        dlg.exec_()
        dlg.deleteLater()
    def configure(self,settings):
        if (self.pending_settings or not self.status or time.monotonic()-self.gate_at>.32
            or self.status.get('manual_held') or self.status.get('estop')):return False
        self.pending_settings=dict(id=uuid.uuid4().hex,values=json.loads(settings.encode()))
        self.change_at=time.monotonic()
        self.heartbeat()
        self.notify('正在切换，自动驾驶暂停')
        return True
    def sync_config(self):
        g=self.status
        if not g.get('settings'):return
        if self.pending_settings:
            if self.pending_settings['id']!=g.get('config_id') or not g.get('config_ready'):
                if time.monotonic()-self.change_at>3.:
                    self.pending_settings=None
                    self.notify('未收到设置确认，请检查连接')
                return
            self.pending_settings=None
            self.notify('已切到手柄测量' if g['settings']['measure_only'] else '设置生效，点启动自动继续')
            if self.mode=='vehicle' and not g['settings']['measure_only']:
                try:
                    dst=FIELD_HOME/'session219.json'
                    dst.parent.mkdir(exist_ok=True,parents=True)
                    tmp=dst.with_suffix('.tmp')
                    tmp.write_text(json.dumps(g['settings']),encoding='utf8')
                    tmp.replace(dst)
                except OSError:self.notify('本次生效，未保存到磁盘')
        self.settings=Settings(**g['settings'])
        self.speed=self.settings.flying
        self.update_config()

    def render(self):
        now=time.monotonic()
        ns=self.node.get_clock().now().nanoseconds
        g=self.status if now-self.gate_at<=.32 else {}
        s=self.state if now-self.state_at<=.21 else {}
        d=self.decision if now-self.decision_at<=.30 else {}
        mode=g.get('mode','unknown')
        enabled=g.get('output_enabled',False)
        extra=mode=='manual'
        speed=g.get('linear_mps',0.)
        raw=g.get('yaw_rps',0.)
        active=enabled and (extra or mode=='auto')
        text=('后退' if speed<0 else '前进' if speed>0 else '原地转向' if abs(raw)>.001 else '停止') if g else '未连接'
        if not g:
            color=GOLD
        elif text=='后退':
            color=RED if int(now*3)%2 else GOLD
        else:
            color=MINT if active and speed>0 else RED
        arrow='↓' if speed<0 else ('←' if raw>.08 else '→' if raw<-.08 else '↑') if speed>0 or abs(raw)>.001 else '■'
        if not g: text='等待连接'
        elif not enabled:text='输出关闭' if not g.get('estop') else '紧急停止'
        elif not active:text='自动暂停'
        elif not speed and not raw:text='零指令'
        if speed>0 and s.get('valid') and max(abs(s['leftRpm']),abs(s['rightRpm']))<5:
            text='等待轮动';color=GOLD
        background='#0d463b' if color==MINT else '#47262d' if color==RED else '#423727'
        if active and speed>0:
            turnmax=float(g.get('manual_yaw_limit_rps',1.)) if extra else float(((d.get('tracking') or {}).get('turn_limit') or .4))
            if not extra:turnmax=min(turnmax,.6 if raw>0 else 1.675)
            scaled=raw/max(.01,turnmax)
            arrow='←' if scaled>=.7 else '↖' if scaled>.04 else '→' if scaled<=-.7 else '↗' if scaled<-.04 else '↑'
        self.word.setText((arrow+'   ' if active else '')+text)
        font=22 if self.height()<655 else 28
        self.word.setStyleSheet('font-size:%dpx;font-weight:700;padding:2px;border-radius:8px;background:%s;color:%s'%(font,background,color))
        heading={'disabled':'输出已关','auto':'自动控制','manual':'手柄控制','paused':'自动已暂停','estop':'紧急停止'}.get(mode,'控制门失联')
        stop=g.get('stop_state')
        if mode=='auto' and stop in ('waiting','stopping','auto_locked_recheck'):
            heading={'waiting':'等待通路','stopping':'等待停稳','auto_locked_recheck':'自动锁停 · 复核中'}[stop]
        cap=((d or {}).get('tracking') or {}).get('phase_cap')
        title=heading+('   ·   上限 %.2f m/s'%cap if cap else '')
        state=((d or {}).get('tracking') or {}).get('state') or {}
        vt=(((d or {}).get('tracking') or {}).get('lya') or {}).get('v_t')
        if vt is not None:
            title+=' · v_t %.2f'%vt
        elif self.profile=='C' and state.get('reference') is not None:
            title+='   ·   '+('适应中' if state.get('adapting') else '待试车')
        if extra:title='手柄控制  ·  自动驾驶已暂停'
        elif mode!='auto':title=heading+'   ·   自动上限 %.2f m/s'%cap if cap else heading
        self.authority.setText(title)
        why=g.get('reason','gate_timeout')
        if mode=='auto' and d and d.get('reason')!='ok':
            why=d['reason']
        if extra:
            why='manual_takeover'
        vision=self.vision if now-self.vision_at<.65 else {}
        failure=vision.get('reason','')
        if not d and failure and failure!='ok' and why in ('startup','output_enabled','output_disabled'):
            why=failure
        self.why.setText({'blocked_view':'自动暂停 · 请确认后继续','lya_stop_envelope':'三点跟踪未通过停车距离检查',
                'insufficient_lya_path':'可见轨迹不足三点'}.get(why,WHY.get(why,why)))
        info=d.get('reason')
        why_text=WHY.get(info,info)
        if self.profile=='C' and d and (d.get('tracking')or{}).get('feasible')==0:
            why_text={'person_ahead':'没有可行路线 · 含疑似行人','vehicle_ahead':'没有可行路线 · 含疑似车辆',
                      'cone_ahead':'没有可行路线 · 含疑似锥桶','route_occupied':'没有可行路线 · 预计有冲突'}.get(info,why_text)
        if extra:self.why.setText('手柄控制中，松开后自动驾驶保持暂停')
        elif mode=='auto' and info=='ok':self.why.setText('路线可通行' if speed>0 else '等待非零输出')
        elif why=='output_disabled':self.why.setText('只观察，未连接电机输出' if self.mode=='shadow' else '启动前先开启输出')
        self.request.setText('规划  %.2f m/s   %+.3f rad/s'%tuple(d['requested']) if d else '规划   等待新画面')
        if d and info!='ok' and mode!='auto':self.request.setText('规划   '+str(why_text))
        if extra:self.request.setText('自动规划仅预览，未执行')
        self.data['sent'].setText('%+.2f   %+.2f'%(speed,raw) if g else '–')
        self.data['sent'].setToolTip('线速度 m/s，角速度 rad/s。左转为正。')
        valid=s.get('valid',False)
        import struct
        hist=g.get('drive_history',[])
        self.data['motor'].setText(('%d / %d rpm'%struct.unpack('<ii',bytes.fromhex(hist[-1][2]))) if hist else '–')
        self.data['gyro'].setText('%+.3f rad/s'%s['gyro'] if valid else '–')
        self.data['wheel'].setText(('%.0f / %.0f rpm'%(s['rightRpm'],s['leftRpm'])) if valid else '–')
        editable=bool(g) and not (extra or g.get('estop') or self.pending_settings)
        self.override_btn.setEnabled(bool(editable and not self.held and not self.requests
            and g.get('paused') and g.get('vmin_stopped') and not g.get('vmin_active')))
        self.tune.setEnabled(editable)
        for b in self.select.values():b.setEnabled(editable)
        while self.history and self.history[0]<now-2:
            self.history.popleft()
        hz=(len(self.history)-1)/(self.history[-1]-self.history[0]) if len(self.history)>1 and d else 0.
        self.data['fps'].setText('%.1f Hz'%hz)
        tm=d.get('dt_ms',{})
        self.data['age'].setText(fmt(tm.get('request'),' ms'))
        self.data['infer'].setText(fmt(tm.get('inference'),'')+' / '+fmt(tm.get('planning'),' ms'))
        self.data['source'].setText(('%.0f / %.0f ms'%((ns-s['wheel_source_ns'])/1e6,(ns-s['gyro_source_ns'])/1e6)) if valid else '–')
        self.checks.setText('   '.join(k+(' ●' if g.get(v) else ' ×') for k,v in [('手柄','joy_fresh'),('车况','state_fresh')])
              + ('   转换 '+('●' if g.get('converter_ready') else '×') if enabled else '   输出关闭'))
        self.detail.setText(('按住仅一次  %.2f / 0.85 m    %.2f / 1.25 s'%(g.get('travel_m',0.),g.get('probe_elapsed_s') or 0.))
                if self.profile=='S' else ('指令单位  m/s  与  rad/s   ·   左转为正' if valid else WHY.get(s.get('reason'),s.get('reason','等待车况'))))
        fresh=now-self.image_at<.32 and bool(d)
        self.detail.setToolTip('')
        if self.profile=='C' and d.get('tracking') and valid:
            report=d['tracking']
            if 'choice' in report:
                gv,gr=report['state']['gain']
                self.detail.setToolTip('左侧偏移为正，负值为右侧。\n与车道中心相差 %.2f m，预计剩余路边距离 %.2f m\n当前刹停要求 %.2f m，模型更新 %d / %d 次。'%(report.get('offset',0.),report.get('margin_m',0.),d.get('stop_m',0.),*report['state']['updates']))
                if 'brake_fit' in state:
                    self.detail.setToolTip(self.detail.toolTip()+'\n转向响应时间 %.2f s，实测归零减速估计 %.2f m/s²，停车检查采用 %.2f m/s²。\n本场转向响应更新 %d 次，制动更新 %d 次。' %
                        (state['tau'][1],state['brake_fit'],state['brake'],state['tau_updates'][1],state['brake_updates']))
                self.detail.setText('可行 %d / %d    选中 #%d    车速 ×%.2f    转向 ×%.2f' %(
                    report['feasible'],report['total'],report['selected'],gv,gr))
            elif 'feasible' in report:
                c=report.get('reason_counts',{})
                self.detail.setText(('可行 %d / %d    路缘 %d    障碍 %d    视野 %d    其他 %d'%(
                    report['feasible'],report['total'],c.get('path_hits_edge',0),c.get('route_occupied',0),
                    c.get('short_stopping_view',0),c.get('no_route',0))) if c else '可行 %d / %d    %s'%(report['feasible'],report['total'],why_text))
            # 只解释这次排序和几何判据，不向控制器反馈标签或人为指定绕行侧。
            details=self.detail.toolTip().splitlines()
            if 'choice' in report:
                details.append('候选逐条评分，最高分 #%d。该轨迹预测最小障碍余量 %.2f m（显示上限 4 m）。' %
                               (report['selected'],report.get('gap_m',0.)))
            if 'network' in report:
                details.append('选路网络  '+str(report['network']))
                if 'choice_delta' in report:details.append('前两条路线评分相差 %.3f。分数只用于排序。'%report['choice_delta'])
            elif report.get('feasible')==0:
                details.append('通过检查的路线为 0，选路网络没有接到候选。')
                for cause in report.get('conflict_details',[])[:4]:
                    entity=report['occupancy'][cause['track']]
                    desc={1:'疑似行人',3:'疑似车辆',91:'疑似桶'}.get(entity.get('label'),'遮挡')
                    origin={'follow':'续跟','new':'新建','update':'更新','memory':'记忆'}.get(entity.get('via'),'观测')
                    details.append('%s · %s  前方 %.1f m  挡住 %d 条，其中前进冲突 %d、制动冲突 %d，可重叠。'%(
                        desc,origin,entity['x'],cause['either'],cause['advance'],cause['brake']))
            if report.get('reasons'):
                why=report['reasons']
                details.append('候选首个未通过项   路缘 %d   障碍 %d   视野 %d   路径 %d' %
                               tuple(why.count(x) for x in ('path_hits_edge','route_occupied','short_stopping_view','no_route')))
            hits=report.get('person_boxes',[])
            occupied=[o for o in report.get('occupancy',())if o.get('label')==1]
            levels=report.get('admission') or {}
            if levels.get('start_min'):
                details.append('新目标 ≥ %.2f   续跟 ≥ %.2f   续跟只能匹配已确认的物体。'%(levels['start_min'],levels['follow_min']))
            if levels.get('occlusions'):
                details.append('近处有 %d 片新的大面积遮挡，依据相机画面变化，未判为行人。'%levels['occlusions'])
            peak=levels.get('person_peak',hits[0][0] if hits else None)
            if peak is not None:
                if levels.get('person_inputs'):
                    details.append('人形原框 %d 个，最高 %.3f。低于新建门槛 %d 个，其中 %d 个低于续跟门槛。'%(
                        levels['person_inputs'],peak,levels['person_below_start'],levels['person_below_follow']))
                if not occupied:details.append('人形候选未作为行人参与避障。')
            via={'new':'新建','update':'更新','follow':'续跟','memory':'记忆'}
            if occupied:
                near=min(occupied,key=lambda o:abs(o['x']))
                self.detail.setText(self.detail.text()+'    人形%s %.2f'%(via.get(near.get('via'),'观测'),near.get('score',0.)))
            for o in occupied[:3]:
                details.append('人形%s   最近 %.3f   历史最高 %.3f   前方 %.2f m   左向 %.2f m   上次观测 %.2f s 前' %
                        (via.get(o.get('via'),'观测'),o.get('score',0.),o.get('peak',0.),o['x'],o['y'],o['age']))
            self.detail.setToolTip('\n'.join(details))
        self.live.setText('实时' if fresh else '画面过期')
        tone(self.live,MINT if fresh else GOLD)
        if self.current_jpeg is not None and fresh:
            pix=G.QPixmap()
            if pix.loadFromData(self.current_jpeg,'JPG'):
                self.camera.setPixmap(pix.scaled(self.camera.size(),C.Qt.KeepAspectRatio,C.Qt.SmoothTransformation))
            self.current_jpeg=None
        elif not fresh:
            self.camera.setText(WHY.get(failure,'等待新画面  ·  检查 ZED、CameraInfo 和权重')
                + ('\n相机到达时已有 %.0f ms'%(vision.get('ingress_ms') or 0.) if failure and failure!='ok' else ''))
        self.painted=fresh
        can=self.mode!='shadow' and bool(g) and not g.get('estop') and not extra
        self.buttons['enable'].setEnabled(can and not enabled and g.get('joy_fresh',False)
                 and bool(d) and g.get('state_fresh',False) and not self.audit.failed)
        self.buttons['pause'].setEnabled(can and enabled and active)
        self.buttons['stop'].setEnabled(self.mode!='shadow')
        if self.requests:self.buttons['enable'].setEnabled(False)
        if self.profile=='S':
            self.buttons['hold'].setEnabled(self.held or (can and enabled and g.get('paused',False) and g.get('state_fresh',False)
                and g.get('converter_ready',False) and g.get('joy_fresh',False) and info=='ok'
                and g.get('resting',False)))
        else:
            self.buttons['go'].setEnabled(can and enabled and bool(d) and not self.audit.failed and g.get('paused',False) and g.get('view_ready')=='ok'
                                         and g.get('converter_ready',False) and g.get('state_fresh',False) and g.get('joy_fresh',False))
        if (self.requests or self.pending_settings or not g.get('config_ready',True)) and 'go' in self.buttons:self.buttons['go'].setEnabled(False)
        if 'go' in self.buttons:self.buttons['go'].setText('继续自动' if g.get('reason') in ('manual_released','operator_pause','blocked_view') else '启动自动')
        tip=('无车道短测  ·  仅在已清空封闭直道按住，松手停。达到上限后必须松开。' if self.profile=='S' else
             '手柄松开后保持停车，点继续才恢复。Esc 关闭输出。')
        if self.mode=='shadow':
            tip='输出关闭'
        elif extra:tip='手柄已接管。松开后须点「继续自动」。'
        elif not enabled:tip='先开启输出，再启动自动驾驶。开启输出后手柄可接管。'
        elif g.get('paused'):tip='自动驾驶已暂停。确认可通行后再启动。'
        if not g.get('joy_fresh',False):
            tip='等待手柄心跳。配对并检查 L2/R2 已松开。'
        elif not valid:
            tip='车况不可用  ·  '+WHY.get(s.get('reason'),s.get('reason','等待轮速和陀螺'))
        elif why=='weak_drive_response':
            tip='两轮持续跟不上请求。保持停机，查地面阻力、左右响应、传动和电机使能。'
        elif why in ('right_wheel_unresponsive','left_wheel_unresponsive'):
            tip='单侧未按请求转动，保持停机。比对两轮指令、回传与实际转动。'
        elif why=='no_wheel_response':
            tip='已锁停。确认急停、车轮和电机信号，先查日志，不自动加油重试。'
        elif failure and failure!='ok':
            tip=WHY.get(failure,failure)+'  ·  相机入口 %.0f ms'%(vision.get('ingress_ms') or 0.)
        if not enabled and not g.get('estop') and self.profile=='C':
            missing=[]
            if not fresh:missing.append('ZED 画面')
            if not valid:missing.append({'no_usable_gyro':'VectorNav 陀螺'}.get(s.get('reason'),'轮速或陀螺'))
            if missing:tip='等待 '+'、'.join(missing)+'，检查 OA 是否仍在运行'
        if self.pending_settings:tip='设置同步中'
        if self.audit.failed:
            tip='本次日志写入失败，请检查磁盘'
        if self.profile=='C':
            measuring=bool(g.get('floor_probe'))
            btn=self.buttons['hold']
            btn.setVisible(measuring)
            self.buttons['go'].setVisible(not measuring)
            btn.setEnabled(measuring and can and enabled and not self.pending_settings and
                not self.audit.failed and (self.held or g.get('vmin_ready',False)))
            if measuring:
                why_probe=g.get('vmin_reason')
                self.buttons['go'].setEnabled(False)
                self.authority.setText('Vmin 直行测量 · 松手停')
                if not enabled:tip='先开启输出，清空前方，按住测 Vmin'
                elif g.get('vmin_active'):tip='正在直行测 Vmin  %.2f m/s · 松手停'%g['linear_mps']
                elif why_probe:tip=WHY.get(why_probe,why_probe)
                elif g.get('vmin_view')!='ok':tip=WHY.get(g.get('vmin_view'),'等待前方通路')
                elif not g.get('joy_fresh'):tip='等待手柄连接'
                elif not g.get('vmin_ready'):tip='等待停稳、车况与控制门就绪'
                else:tip='清空前方，按住测 Vmin，车辆将前移 · 松手停'
                if extra:tip=g['floor_probe']['text']
        notice=self.notification if now<self.until else tip
        if extra or why in ('no_wheel_response','weak_drive_response','left_wheel_unresponsive','right_wheel_unresponsive') or g.get('floor_probe'):
            notice=tip
        elif mode=='auto' and info=='ok' and (tm.get('request') or 0)>170:
            notice='图像到请求 %.0f ms，接近时限。检查相机积压和决策频率。'%tm['request']
        if self.pending_settings:notice='正在同步本车参数，相机和录包继续运行'
        self.note.setText(notice)
        rec=self.rec.status()
        self.buttons['rec'].setText('停止录包' if rec.state=='recording' else '开始录包')
        self.buttons['rec'].setEnabled(rec.state not in ('stopping','starting'))
        self.buttons['rec'].setStyleSheet('background:#7b3342;border:1px solid #fc8494;' if rec.state=='recording' else '')
        self.recinfo.setText({'idle':'自动日志已开','starting':'准备录包','recording':'● 录制中','stopping':'正在保存',
                              'partial':'已存包 · 缺少话题','saved':'已保存 · %s 条'%rec.messages,'error':'录包失败，查看详情'}.get(rec.state,''))
        self.recinfo.setToolTip(rec.error or rec.path or str(self.audit.path))
        if rec.state in ('error','partial'):
            self.note.setText(rec.error[:65])

    def closeEvent(self,event):
        if self.closed:
            event.accept()
            return
        self.closed=True
        self.timer.stop()
        if rclpy.ok():
            self.release()
            if self.mode!='shadow':
                self.action('stop')
                end=time.monotonic()+.36
                while rclpy.ok() and time.monotonic()<end and self.status.get('output_enabled',True):
                    rclpy.spin_once(self.node,timeout_sec=.012)
        self.rec.close()
        self.audit.close()
        event.accept()


def main(args=None):
    rclpy.init(args=args)
    app=W.QApplication(['ConceptField'])
    node=Node('field_panel',namespace='/concept')
    window=FieldPanel(node)
    window.show()
    signal.signal(signal.SIGINT,lambda *_:C.QTimer.singleShot(0,window.close))
    signal.signal(signal.SIGTERM,lambda *_:C.QTimer.singleShot(0,window.close))
    try:
        app.exec_()
    finally:
        window.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
