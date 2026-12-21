"""短段试验用 Foxy 感知适配器。保留原图时间戳、话题映射和单帧队列。"""
import json
import os
from pathlib import Path
import sys
import time
import uuid

from field_contract import CAMERA,TOPICS,WEIGHT,directory,require,stock,validate_process


def output_messages(out,header,bridge,Int32,String):
    # 把所有消息构造好再发布，避免转换失败时只发布部分图。
    result={}
    for key,encoding in (("lane_overlay","bgr8"),("lane_mask","mono8"),
                         ("object_overlay","bgr8"),("obstacle_mask","mono8")):
        msg=bridge.cv2_to_imgmsg(getattr(out,key),encoding=encoding)
        msg.header=header
        result[key]=msg
    payload=out.detections_payload()
    payload["header"]={"stamp":{"sec":header.stamp.sec,"nanosec":header.stamp.nanosec},"frame_id":header.frame_id}
    result["red_pixels_count"]=Int32(data=int(out.red_pixels_count))
    result["traffic_light_state"]=String(data=out.traffic_light_state)
    result["detections_json"]=String(data=json.dumps(payload,allow_nan=False))
    return result


def guard(node,pump):
    until=time.monotonic()+2.
    while time.monotonic()<until:
        pump()
    if node.count_publishers(CAMERA)==0:
        node.get_logger().info("Waiting for the camera. Start allnodes in another terminal.")
        while node.count_publishers(CAMERA)==0:
            pump()
    for key in (1,2):
        active=[r[key] for r in TOPICS if node.count_publishers(r[key])>0]
        require(not active,"Stop any other perception publisher before starting: "+repr(active))
    require(node.count_publishers(CAMERA)==1,"Expected one left undistorted camera publisher")


def main(name,argv):
    cat,mode=validate_process(name,argv)
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy,QoSProfile,ReliabilityPolicy
    from sensor_msgs.msg import Image
    from std_msgs.msg import Int32,String
    from perception import load,prime

    class Experiment(Node):
        def __init__(self):
            super().__init__("yolop_a3_perception")
            arguments={"weights":str(directory(name)/WEIGHT),"device":"cuda","score_threshold":.5,
                       "input_image_topic":CAMERA}
            for key,expected in arguments.items():
                got=self.declare_parameter(key,expected).value
                require(got==expected,"Unexpected ROS parameter "+key)
            require(not self.get_parameter("use_sim_time").value,"Real camera stamps required")
            self.bridge=CvBridge()
            self.model=load(name,cat,stock(),"cuda")
            differences=prime(self.model,name)
            self.get_logger().info("Local startup samples checked. Differing pixels "+str(differences))
            guard(self,lambda:rclpy.spin_once(self,timeout_sec=.1))
            qos=QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
            events=("lane_mask","lane_overlay","obstacle_mask","object_overlay","detections_json",
                    "traffic_light_state","red_pixels_count")
            types=(Image,Image,Image,Image,String,String,Int32)
            self.sinks={}
            target=1 if mode=="shadow" else 2
            for k,msg_type,topics in zip(events,types,TOPICS):
                sink=self.create_publisher(msg_type,topics[0],1)
                require(sink.topic_name==topics[target],"Unexpected output topic "+sink.topic_name)
                self.sinks[k]=sink
            self.received=0
            self.run_id=uuid.uuid4().hex
            topic="/a3_shadow/experiment" if mode=="shadow" else "/vectornav/experiment"
            self.identity=self.create_publisher(String,topic,5)
            self.source=self.create_subscription(Image,CAMERA,self.receive,qos)

        def receive(self,message):
            started=time.perf_counter()
            start_ns=self.get_clock().now().nanoseconds
            arr=self.bridge.imgmsg_to_cv2(message,desired_encoding="bgr8")
            require(arr.shape==(360,640,3),"Expected nHD 640x360 BGR")
            outcome=self.model.predict(arr)
            payload=output_messages(outcome,message.header,self.bridge,Int32,String)
            for topic,msg in payload.items():
                self.sinks[topic].publish(msg)
            self.received+=1
            stamp=message.header.stamp
            source_ns=stamp.sec*1000000000+stamp.nanosec
            end_ns=self.get_clock().now().nanoseconds
            identity=dict(schema=cat["schema"],profile=name,sha256=cat["profiles"][name]["weight"],
                          run=self.run_id,mode=mode,sequence=self.received,sec=stamp.sec,nanosec=stamp.nanosec,
                          frame_id=message.header.frame_id,source_to_start_ms=round((start_ns-source_ns)/1e6,3),
                          source_to_publish_ms=round((end_ns-source_ns)/1e6,3),
                          callback_ms=round(1000.*(time.perf_counter()-started),3))
            self.identity.publish(String(data=json.dumps(identity,allow_nan=False)))
            if self.received==1 or self.received%300==0:
                self.get_logger().info("profile={} frames={} header={}.{:09d}".format(
                    name,self.received,stamp.sec,stamp.nanosec))

    rclpy.init(args=list(argv))
    node=None
    try:
        node=Experiment()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
