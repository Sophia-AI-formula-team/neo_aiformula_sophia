"""Run only in an isolated localhost ROS domain. No vehicle or command publishers."""
import os
assert os.environ['ROS_LOCALHOST_ONLY']=='1' and os.environ['ROS_DOMAIN_ID']=='87'
import json,time,threading,sqlite3,subprocess,signal,tempfile
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np,cv2,rclpy
from rclpy.serialization import deserialize_message
from concept_field.drive import Driver,HONDA,String,CompressedImage
from concept_field.cycle import FieldCycle
from concept_control_gate.session import Settings
from concept_field.recorder import TOPICS,CAMERA_TOPIC,DECISION_TOPIC
inp='/concept/view/input/compressed'
topics={CAMERA_TOPIC:CompressedImage,inp:CompressedImage,DECISION_TOPIC:String}
assert set(topics)<=set(TOPICS)
settings=Settings('direct',1.,2.,0.,0.,measure_only=True)
cy=FieldCycle.__new__(FieldCycle)
cy.settings=settings
cy.ctrl=None
ns=1700000000000000001
state=dict(valid=True,wheel_source_ns=ns,gyro_source_ns=ns,leftRpm=0.,rightRpm=0.,gyro=0.)
cmd=[]; audit=[]; camera=[]; source=[]
def sink(rows):
    return NS(publish=rows.append,get_subscription_count=lambda:1)
d=NS(settings=settings,profile='C',speed=2.,inline=True,last_stamp=0,state=state,cycle=cy,
    config_id='test',cmd=sink(cmd),plan=sink([]),count=0,history=[],decisions=sink(audit),
    ready=threading.Condition(),done=False,input_view=sink(source),overlay=sink(camera),
    get_clock=lambda:NS(now=lambda:NS(nanoseconds=ns+1000)))
im=np.zeros((360,640,3),np.uint8); im[:,:,0]=40
mask=np.zeros(im.shape[:2],bool)
frame=dict(bgr=im,road=mask,lane=mask,boxes=np.array([[60,80,100,180],[200,90,240,190],[300,50,350,130],[450,70,520,120]]),labels=[1,91,3,10],scores=[.71,.21,.81,.56])
Driver.process(d,ns,time.monotonic_ns(),ns,'test',HONDA,frame,dict(raw_spatial_std=10.))
d.overlay.publish=lambda msg:(camera.append(msg),setattr(d,'done',True))
Driver.preview(d)
a=json.loads(audit[0].data)
assert a['reason']=='manual_measurement_only' and a['objects']==[] and a['tracking'] is None
assert len(cmd)==1 and cmd[0].twist.linear.x==cmd[0].twist.angular.z==0
assert [r['class_id'] for r in a['raw_detections']]==frame['labels']
assert bytes(source[0].data)==cv2.imencode('.jpg',im,[cv2.IMWRITE_JPEG_QUALITY,85])[1].tobytes()
msgs={inp:source[0],CAMERA_TOPIC:camera[0],DECISION_TOPIC:audit[0]}
rclpy.init()
node=rclpy.create_node('bbox_test')
pubs={k:node.create_publisher(t,k,5) for k,t in topics.items()}
with tempfile.TemporaryDirectory() as tmp:
    path=Path(tmp)/'check'
    p=subprocess.Popen(['ros2','bag','record','-o',str(path),*topics],start_new_session=True)
    try:
        for _ in range(150):
            if all(v.get_subscription_count() for v in pubs.values()):break
            time.sleep(.1)
        else:raise RuntimeError('recorder discovery')
        for k,v in pubs.items():v.publish(msgs[k])
        time.sleep(.8)
    finally:
        if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
        p.wait(timeout=15)
        node.destroy_node();rclpy.shutdown()
    db=sqlite3.connect(str(next(path.glob('*.db3'))))
    rows={k:deserialize_message(blob,topics[k]) for k,blob in db.execute('select name,data from messages join topics on topics.id=messages.topic_id')}
    assert rows[inp]==source[0] and rows[CAMERA_TOPIC]==camera[0]
    det=json.loads(rows[DECISION_TOPIC].data)
    assert det==a and det['capture_ns']==ns
    view=cv2.imdecode(np.frombuffer(rows[CAMERA_TOPIC].data,np.uint8),1)
    for row,box,score in zip(det['raw_detections'],frame['boxes'],frame['scores']):
        assert row['xyxy']==box.tolist() and row['score']==score
        x,y,_,_=box
        assert view[y+25,x,1]>130
    for k in [inp,CAMERA_TOPIC]:
        stamp=rows[k].header.stamp
        assert stamp.sec*10**9+stamp.nanosec==ns
    print('PASS ROS bag 3 topics, 4 boxes, scores, pixels, stamps, clean JPEG, manual cmd captured locally')
