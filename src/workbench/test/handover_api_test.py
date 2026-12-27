"""Guarded HIL commands and honest pending acknowledgements; no robot tasks."""
import os
os.environ.update(ROS_DOMAIN_ID='217',ROS_LOCALHOST_ONLY='1')
os.environ.pop('CYCLONEDDS_URI',None)
import json,subprocess,tempfile,threading,time
from pathlib import Path
from urllib.request import Request,urlopen
from urllib.error import HTTPError
import rclpy
from std_msgs.msg import String
from rclpy.qos import QoSProfile,DurabilityPolicy
root=Path(__file__).resolve().parents[3]
rclpy.init();node=rclpy.create_node('handover_api_fixture');stop=threading.Event();commands=[]
state=dict(stream_id='hil-fixture',mode='vla',requested_mode='vla',epoch=7,paused=False,handover_supported=True,handover_ready=True,handover={})
pub=node.create_publisher(String,'/reference/status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
def receive(m):
 c=json.loads(m.data);commands.append(c)
 assert c['stream_id']=='hil-fixture' and 0<c['expires_ns']-time.time_ns()<=1_000_000_000
 assert c['expected_epoch']==state['epoch'] and c['expected_mode']==state['mode']
 state.update(epoch=state['epoch']+1,requested_mode=c['handover'],handover=dict(request_id=c['request_id'],to=c['handover'],phase='waiting'))
node.create_subscription(String,'/reference/command',receive,8)
def spin():
 while not stop.is_set():
  pub.publish(String(data=json.dumps(state)));rclpy.spin_once(node,timeout_sec=.02);time.sleep(.02)
thread=threading.Thread(target=spin);thread.start()
def http(path,body=None):
 with urlopen(Request('http://127.0.0.1:28085'+path,data=None if body is None else json.dumps(body).encode(),headers={'Content-Type':'application/json'}),timeout=5) as r:return json.load(r)
def rejected(body):
 try:http('/api/reference/handover',body);raise AssertionError('invalid handover accepted')
 except HTTPError as e:assert e.code==409
with tempfile.TemporaryDirectory() as tmp:
 with open(tmp+'/log','w') as log:
  p=subprocess.Popen([str(root/'install/robot_workbench/lib/robot_workbench/workbench'),'--host','127.0.0.1','--port','28085','--state-dir',tmp+'/state','--collections-dir',tmp+'/collections'],cwd=root,stdout=log,stderr=subprocess.STDOUT)
  try:
   for _ in range(150):
    try:
     s=http('/api/status')
     if s.get('reference_status',{}).get('stream_id')=='hil-fixture':break
    except OSError:pass
    time.sleep(.05)
   else:raise AssertionError('no fixture status')
   http('/api/target',dict(target='robot',assembly='g1_revo2'))
   body=dict(target='robot',assembly='g1_revo2',stream_id='hil-fixture',request_id='take',expected_mode='vla',expected_epoch=7,source='retarget')
   for change in [dict(stream_id='old'),dict(expected_epoch=6),dict(expected_mode='retarget'),dict(source='planner')]:rejected({**body,**change})
   assert not commands
   reply=http('/api/reference/handover',body);assert reply['ok'] and reply['handover']['phase']=='waiting'
   assert state['mode']=='vla' and len(commands)==1
   assert http('/api/reference/handover',body)['ok'] and len(commands)==1
   rejected({**body,'source':'vla'})
   state.update(mode='retarget');state['handover']['phase']='applied';time.sleep(.2)
   assert http('/api/reference/handover',body)['handover']['phase']=='applied'
   state['paused']=True;time.sleep(.2)
   rejected({**body,'request_id':'give','source':'vla','expected_mode':'retarget','expected_epoch':8})
   state['paused']=False;time.sleep(.2)
   reply=http('/api/reference/handover',{**body,'request_id':'give','source':'vla','expected_mode':'retarget','expected_epoch':8})
   assert reply['ok'] and reply['handover']['phase']=='waiting' and len(commands)==2
   print('PASS handover API: stale requests, pending versus applied, retries, pause and both directions; no tasks started')
  finally:
   p.terminate();p.wait(timeout=5);stop.set();thread.join();node.destroy_node();rclpy.shutdown()
