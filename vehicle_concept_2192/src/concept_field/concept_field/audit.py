"""每场自动生成轻量本地记录。只写内部状态，不订阅最终发往 CAN 的话题。"""
from collections import deque
import json, os, time, uuid
from pathlib import Path


class Audit:
    def __init__(self,profile,mode,speed):
        folder=Path(os.getenv('FIELD_LOG_DIR','~/concept-field/logs')).expanduser()
        folder.mkdir(parents=True,exist_ok=True)
        run=time.strftime('%Y%m%d-%H%M%S')+'-'+profile+'-'+mode+'-'+uuid.uuid4().hex[:6]
        self.path=folder/(run+'.jsonl')
        self.file=self.path.open('x',encoding='utf8',buffering=32768)
        self.last_sync=0.
        self.latest=0
        self.last_edge=0
        self.last_gate=None
        self.last_gate_at=0
        self.failed=False
        self.write('run',dict(profile=profile,mode=mode,speed=speed,revision='2.7.7',vision=__import__('os').environ.get('CONCEPT_VISION','B14')))

    def write(self,event,payload):
        if self.failed:
            return
        try:
            self.file.write(json.dumps([time.time_ns(),event,payload],allow_nan=False,separators=(',',':'))+'\n')
            if time.monotonic()-self.last_sync>.4:
                self.file.flush()
                self.last_sync=time.monotonic()
        except (OSError,ValueError,TypeError):
            self.failed=True

    def gate(self,data):
        trace=data.get('clock_trace',{})
        for event in trace.get('edges',()):
            if event['seq']>self.last_edge:
                self.write('software_output',event)
                self.last_edge=event['seq']
        key=(data['mode'],data['reason'],data['converter_ready'],data['state_fresh'],data['joy_fresh'])
        if self.last_gate!=key or time.monotonic()-self.last_gate_at>.2:
            self.last_gate=key
            self.last_gate_at=time.monotonic()
            fields=('t','mode','reason','output_enabled','manual_held','paused','linear_mps','yaw_rps',
                    'converter_ready','joy_fresh','state_fresh','view_ready','travel_m','heading_rad')
            self.write('gate',dict({k:data.get(k) for k in fields},
                state_error=trace.get('last_invalid_state'),panel_error=trace.get('panel_rejection'),
                can=trace.get('can_publish'),graph_conflict=trace.get('graph_conflict'),record_error=trace.get('record_error')))
        new=[]
        for row in trace.get('recent_requests',()):
            if row['seq']<=self.latest:
                continue
            if row.get('result')=='accepted' and not row.get('first_dispatch_ns') and row==trace.get('accepted'):
                break
            new.append(row)
            self.latest=row['seq']
        if new:
            self.write('dispatch',new)

    def close(self):
        self.write('close',{})
        self.file.close()
