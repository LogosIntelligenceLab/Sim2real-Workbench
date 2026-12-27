"""Workbench reset acknowledgement and instance checks on an isolated ROS domain."""
import os
os.environ.update(ROS_DOMAIN_ID='218', ROS_LOCALHOST_ONLY='1')
os.environ.pop('CYCLONEDDS_URI',None)
import json,subprocess,sys,tempfile,threading,time
from pathlib import Path
from urllib.request import Request,urlopen
from urllib.error import HTTPError
import rclpy
from std_msgs.msg import String
from rclpy.qos import QoSProfile,DurabilityPolicy
root=Path(__file__).resolve().parents[3]
def main():
 rclpy.init();node=rclpy.create_node('reset_api_fixture');stop=threading.Event();commands=[]
 state=dict(stream_id='fixture',mode='vla',requested_mode='vla',paused=False,vla_reset_supported=True,vla_reset_ready=True)
 pub=node.create_publisher(String,'/reference/status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
 def receive(m):
  c=json.loads(m.data);commands.append(c)
  assert c['stream_id']=='fixture' and 0<c['expires_ns']-time.time_ns()<=1_000_000_000
  state.update(paused=True,vla_reset_request_id=c['request_id'])
 node.create_subscription(String,'/reference/command',receive,8)
 def spin():
  while not stop.is_set():
   pub.publish(String(data=json.dumps(state)));rclpy.spin_once(node,timeout_sec=.02);time.sleep(.02)
 thread=threading.Thread(target=spin);thread.start()
 def http(path,body=None):
  req=Request('http://127.0.0.1:28086'+path,data=None if body is None else json.dumps(body).encode(),headers={'Content-Type':'application/json'})
  with urlopen(req,timeout=5) as r:return json.load(r)
 with tempfile.TemporaryDirectory() as temp:
  log=open(temp+'/log','w');p=subprocess.Popen([str(root/'install/robot_workbench/lib/robot_workbench/workbench'),'--host','127.0.0.1','--port','28086','--state-dir',temp+'/state','--collections-dir',temp+'/collections'],cwd=root,stdout=log,stderr=subprocess.STDOUT)
  try:
   for _ in range(150):
    try:
     s=http('/api/status')
     if s.get('reference_status',{}).get('stream_id')=='fixture':break
    except OSError:pass
    time.sleep(.05)
   else:raise AssertionError('no fixture status')
   body=dict(target=s['target'],assembly=s['assembly'],stream_id='wrong',request_id='reset-test')
   try:http('/api/reference/reset',body);raise AssertionError('stale stream accepted')
   except HTTPError as e:assert e.code==409
   assert not commands
   body['stream_id']='fixture';assert http('/api/reference/reset',body)['ok']
   assert len(commands)==1 and commands[0]['reset_vla']
   assert http('/api/reference/reset',body)['ok'];assert len(commands)==1
   assert http('/api/status')['reference_status']['paused']
   print('PASS: reset API rejects stale instance; sends bounded command; waits for paused acknowledgement; retry does not resend.')
  finally:
   p.terminate();p.wait(timeout=5);log.close();stop.set();thread.join();node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
