"""Source selection persistence, launch commands, profile and lifecycle isolation."""
import json,os,socket,subprocess,sys,tempfile,time
from pathlib import Path
from isolated_configs import config_workspace, enable_body_input
from urllib.request import Request,urlopen
from urllib.error import HTTPError
root=Path(sys.argv[1]).resolve()
with tempfile.TemporaryDirectory(prefix='body-source-') as directory:
 base=Path(directory)
 workspace=config_workspace(root, base)
 with socket.socket() as s:s.bind(('127.0.0.1',0));port=s.getsockname()[1]
 env={**os.environ,'ROS_DOMAIN_ID':'78','ROS_LOCALHOST_ONLY':'1'};env.pop('CYCLONEDDS_URI',None)
 env['SIM2REAL_WORKSPACE']=str(workspace)
 args=[sys.argv[2] if len(sys.argv)>2 else str(root/'install/robot_workbench/lib/robot_workbench/workbench'),'--host','127.0.0.1','--port',str(port),'--state-dir',str(base/'state'),'--collections-dir',str(base/'collections')]
 def api(path='/api/status',body=None):
  with urlopen(Request(f'http://127.0.0.1:{port}'+path,data=None if body is None else json.dumps(body).encode(),headers={'Content-Type':'application/json'}),timeout=5) as r:return json.load(r)
 def reject(path,body):
  try:api(path,body)
  except HTTPError as e:assert e.code==409;return
  raise AssertionError((path,body))
 p=None
 def start():
  global p
  p=subprocess.Popen(args,env=env,stdout=subprocess.DEVNULL)
  for _ in range(100):
   try:return api()
   except OSError:time.sleep(.05)
  raise AssertionError('server startup')
 selection={'target':'robot','assembly':'g1_revo2'}
 try:
  saved=base/'state/input-source-robot-g1_revo2.json'
  saved.parent.mkdir()
  saved.write_text(json.dumps({'source':'body'}))
  default=start()
  assert default['input_source']=='vr' and default['input_sources']=={'vr':'PICO'}
  reject('/api/input-source',{**selection,'source':'body'})
  p.terminate();p.wait(timeout=5)
  enable_body_input(workspace, simulator=True)
  filtered=start()
  assert filtered['input_sources']=={'vr':'PICO'} and filtered['input_source']=='vr'
  p.terminate();p.wait(timeout=5)
  saved.unlink()
  enable_body_input(workspace)
  configured=start()
  assert configured['input_source']=='vr' and configured['input_sources']=={'vr':'PICO','body':'Motion capture'}
  api('/api/retarget/config',{**selection,'config':'umr.json'})
  api('/api/input-source',{**selection,'source':'body'})
  s=api();assert s['input_source']=='body' and s['retarget_config']=='gmr.json'
  assert {'gmr.json','umr.json'} <= set(s['retarget_configs']),s['retarget_configs']
  assert s['input_capabilities']['topic']=='/human/body_input' and not s['input_capabilities']['controller']
  assert not s['capabilities']['pico_guide']
  for module in ('retarget','wbc','collection'):
   cmd=s['modules'][module]['command'];assert cmd[cmd.index('--input-source')+1]=='body',cmd
  assert s['modules']['collection']['command'][s['modules']['collection']['command'].index('--config')+1].endswith('robot.yaml')
  # A normalized source reuses the same solver profiles independently of VR.
  api('/api/retarget/config',{**selection,'config':'umr.json'})
  assert api()['retarget_height_mode']=='none'
  api('/api/retarget/config',{**selection,'config':'gmr.json'})
  modes=[]
  if s['planner_configs']:
   modes.append('planner')
  else:
   reject('/api/reference/config',{**selection,'source':'planner'})
  assert s['input_capabilities']['web_controls']
  if s['capabilities']['vla']:
   modes.append('vla')
  else:
   reject('/api/reference/config',{**selection,'source':'vla'})
  for mode in (*modes,'retarget'):
   api('/api/reference/config',{**selection,'source':mode})
   selected=api();assert selected['reference_mode']==mode and selected['input_source']=='body'
   cmd=selected['modules'][selected['reference_source']]['command']
   assert cmd[cmd.index('--initial-mode')+1]==mode
  api('/api/input-source',{**selection,'source':'vr'})
  vr=api()
  hybrid={**selection,'source':'retarget+planner'}
  if vr['planner_config'] in vr['hybrid_planner_configs']:
   api('/api/reference/config',hybrid)
   assert api()['reference_mode']=='retarget+planner'
  else:
   reject('/api/reference/config',hybrid)
  api('/api/reference/config',{**selection,'source':'retarget'})
  api('/api/input-source',{**selection,'source':'body'})
  assert api()['reference_mode']=='retarget'
  reject('/api/tasks/retarget/start',{'request_id':'stale','input_source':'vr'})
  for name in ('retarget','planner','wbc','collection'):
   stat=Path(f'/proc/{os.getpid()}/stat').read_text();ticks=stat[stat.rfind(')')+2:].split()[19]
   path=base/f'state/{name}.json';path.write_text(json.dumps({'pid':os.getpid(),'identity':f'{os.getpid()}:{ticks}','status':'running','started_unix_s':int(time.time())}))
   reject('/api/input-source',{**selection,'source':'vr'});path.unlink()
  p.terminate();p.wait(timeout=5);assert start()['input_source']=='body'
  api('/api/input-source',{**selection,'source':'vr'});assert api()['retarget_config']=='umr.json'
  api('/api/target',{'target':'simulator','assembly':'g1'})
  assert api()['input_source']=='vr'
  api('/api/input-source',{'target':'simulator','assembly':'g1','source':'body'})
  cmd=api()['modules']['collection']['command'];assert cmd[cmd.index('--config')+1].endswith('simulator.yaml') and '--body-only' in cmd
  print('Single and multiple sources, selection persistence, launch args, profiles, lifecycle locks and per-target isolation passed')
 finally:
  if p and p.poll() is None:p.terminate();p.wait(timeout=5)
