"""Persist RTC settings and propagate CLI without starting robot tasks."""
import os
os.environ.update(ROS_DOMAIN_ID='223',ROS_LOCALHOST_ONLY='1')
os.environ.pop('CYCLONEDDS_URI',None)
import json,socket,subprocess,sys,tempfile,time
from pathlib import Path
from urllib.request import Request,urlopen
from urllib.error import HTTPError
root=Path(__file__).resolve().parents[3]
binary=sys.argv[1] if len(sys.argv)>1 else str(root/'install/robot_workbench/lib/robot_workbench/workbench')
def http(path,body=None):
 with urlopen(Request('http://127.0.0.1:28087'+path,data=None if body is None else json.dumps(body).encode(),headers={'Content-Type':'application/json'}),timeout=8) as r:return json.load(r)
with tempfile.TemporaryDirectory() as tmp:
 with open(tmp+'/log','w') as log:
  p=subprocess.Popen([binary,'--host','127.0.0.1','--port','28087','--state-dir',tmp+'/state','--collections-dir',tmp+'/collections'],cwd=root,stdout=log,stderr=subprocess.STDOUT)
  try:
   for _ in range(120):
    try:s=http('/api/status');break
    except OSError:time.sleep(.1)
   http('/api/target',dict(target='robot',assembly='g1_revo2'))
   initial=http('/api/status')
   assert initial['vla_settings']['instruction']==''
   cmd=initial['modules']['retarget']['command']
   assert cmd[cmd.index('--instruction')+1]==''
   body=dict(target='robot',assembly='g1_revo2',host='127.0.0.1',port=10093,instruction='pick pillow',enable_rtc=True,execution_steps=20,prefix_steps=25)
   assert http('/api/reference/vla',body)['ok']
   state=http('/api/status');assert state['vla_settings']['prefix_steps']==25
   assert state['vla_settings']['instruction']==body['instruction']
   cmd=state['modules']['retarget']['command']
   for flag,value in [('--vla-rtc','1'),('--vla-execution-steps','20'),('--vla-prefix-steps','25')]:assert cmd[cmd.index(flag)+1]==value,cmd
   for changes in [dict(instruction='x'*4097),dict(prefix_steps=4096),dict(execution_steps=0),dict(execution_steps=4096),dict(prefix_steps=-1),dict(prefix_steps=1.5)]:
    try:http('/api/reference/vla',{**body,**changes});raise AssertionError('invalid settings accepted')
    except HTTPError as e:assert e.code==409
   assert http('/api/status')['vla_settings']['prefix_steps']==25
   http('/api/reference/vla',{**body,'enable_rtc':False});assert not http('/api/status')['vla_settings']['enable_rtc']
   with socket.socket() as server:
    server.bind(('127.0.0.1',0))
    port=server.getsockname()[1]
    http('/api/reference/vla',{**body,'port':port,'instruction':''})
    http('/api/reference/config',dict(target='robot',assembly='g1_revo2',source='vla'))
    state=http('/api/status')
    assert state['vla_settings']['instruction']==''
    cmd=state['modules']['retarget']['command']
    assert cmd[cmd.index('--instruction')+1]==''
    assert http('/api/reference/vla/connection')==dict(host='127.0.0.1',port=port,reachable=False)
    server.listen()
    assert http('/api/reference/vla/connection')['reachable']
    http('/api/reference/config',dict(target='robot',assembly='g1_revo2',source='retarget'))
    assert http('/api/reference/vla/connection')=={}
   print('PASS RTC persistence, CLI, validation, empty instruction and endpoint checks; no tasks started')
  finally:p.terminate();p.wait(timeout=10)
