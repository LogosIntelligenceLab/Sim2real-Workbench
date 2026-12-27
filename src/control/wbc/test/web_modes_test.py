"""No-PICO web mode integration against native simulator; isolated ROS domain."""
import os
os.environ['ROS_DOMAIN_ID']='219'
os.environ['ROS_LOCALHOST_ONLY']='1'
os.environ.pop('CYCLONEDDS_URI',None)
import json, subprocess, tempfile, threading, time, uuid
from pathlib import Path
from urllib.request import Request,urlopen
from urllib.error import HTTPError
import rclpy
from std_msgs.msg import String
from robot_interfaces.msg import RobotReference,ControlStatus,RobotState
ROOT=Path(__file__).resolve().parents[4]
OUT=ROOT/'out/wbc_web_modes'
OUT.mkdir(parents=True,exist_ok=True)
def http(path,body=None):
    request=Request('http://127.0.0.1:28085'+path,data=None if body is None else json.dumps(body).encode(),headers={'Content-Type':'application/json'})
    with urlopen(request,timeout=5) as response:return json.load(response)
def main():
    processes=[];logs=[];stop=threading.Event();status={};controls=[];robot_states=[];sequence=0
    rclpy.init();node=rclpy.create_node('web_modes_test')
    publisher=node.create_publisher(String,'/sim/control/command',10)
    reference=node.create_publisher(RobotReference,'/robot/reference',10)
    def receive(m):status.clear();status.update(json.loads(m.data))
    node.create_subscription(String,'/sim/control/mode_status',receive,10)
    node.create_subscription(ControlStatus,'/sim/control/status',controls.append,50)
    node.create_subscription(RobotState,'/sim/robot/state',robot_states.append,50)
    ref_stream=str(uuid.uuid4())
    def spin():
        nonlocal sequence
        while not stop.is_set():
            m=RobotReference();m.stream_id=ref_stream;m.sequence=sequence;m.sample_timestamp_ns=time.monotonic_ns();m.schema_version=2;m.asset='g1_29dof';m.joint_pos=[0.]*29;m.root_pos_w=[0.,0.,.793];m.root_quat_wxyz=[1.,0.,0.,0.];reference.publish(m);sequence+=1
            rclpy.spin_once(node,timeout_sec=.01)
            time.sleep(.005)
    thread=threading.Thread(target=spin);thread.start()
    def launch(name,args):
        f=(OUT/(name+'.log')).open('w');logs.append(f)
        p=subprocess.Popen(args,cwd=ROOT,stdout=f,stderr=subprocess.STDOUT);processes.append(p);return p
    def wait(predicate,timeout=15):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            if predicate():return
            assert all(p.poll() is None for p in processes),'test process exited'
            time.sleep(.03)
        raise AssertionError(('timed out',dict(status)))
    def reject(body):
        try:http('/api/wbc/mode',body)
        except HTTPError as e:assert e.code==409;return
        raise AssertionError('invalid transition accepted')
    def body(target):
        s=http('/api/status')['wbc_control']
        return dict(request_id=str(uuid.uuid4()),target='simulator',assembly='g1',stream_id=s['stream_id'],expected_state=s['state'],state=target)
    def change(target):
        b=body(target);assert http('/api/wbc/mode',b)['ok'];wait(lambda:status.get('state')==target);return b
    try:
        with tempfile.TemporaryDirectory(prefix='web-modes-') as temp:
            launch('workbench',[str(ROOT/'install/robot_workbench/lib/robot_workbench/workbench'),'--host','127.0.0.1','--port','28085','--state-dir',temp+'/state','--collections-dir',temp+'/collections'])
            def ready():
                try:return bool(http('/api/status'))
                except OSError:return False
            wait(ready)
            http('/api/target',{'target':'simulator','assembly':'g1'})
            launch('simulator',[str(ROOT/'install/robot_simulator/lib/robot_simulator/simulator_node'),'--scene','empty','--body-only','--state-port','26590','--command-port','26591','--viewer-port','28084','--control-port','26592','--duration','100'])
            launch('wbc',[str(ROOT/'install/robot_wbc/lib/robot_wbc/wbc_node'),'--config',str(ROOT/'configs/robots/g1/wbc/mimiclite_v1_1.yaml'),'--robot-io','zmq','--low-state-port','26590','--low-cmd-port','26591','--motion-ros-asset','g1_29dof','--body-only','--action-topic','/sim/robot/action','--control-status.namespace','/sim','--no-voice-prompts'])
            wait(lambda:bool(robot_states) and bool(controls) and bool(http('/api/status').get('wbc_control')),45)
            assert status['state']=='passive'
            assert node.count_publishers('/pico/controllers')==0
            reject(body('mimiclite'))
            b=body('fixstand');b['stream_id']='wrong';reject(b)
            b=body('fixstand');b['expected_state']='velocity';reject(b)
            # Direct ROS requests also enforce stream and expiration.
            for field,value in [('stream_id','wrong'),('expires_ns',0)]:
                b=body('fixstand');b['expires_ns']=time.time_ns()+750_000_000;b[field]=value
                publisher.publish(String(data=json.dumps(b)))
                wait(lambda:status.get('result',{}).get('request_id')==b['request_id'])
                assert not status['result']['ok'] and status['state']=='passive'
            first=change('fixstand')
            reject(body('velocity'))
            assert http('/api/wbc/mode',first)['ok'],'retry must be idempotent'
            wait(lambda:status.get('stand_complete') is True)
            change('velocity');change('mimiclite');change('velocity');change('passive')
            observed={s.fsm_state for s in controls}
            assert {'passive','fixstand','velocity','mimiclite'}<=observed,observed
            assert node.count_publishers('/pico/controllers')==0
            report={'passed':True,'states':sorted(observed),'pico_publishers':0,'checks':['web acknowledged transitions','stand ramp gate','invalid graph edge','wrong instance','stale expected state','expired ROS command','idempotent retry','return to Passive']}
            (OUT/'test-result.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
    finally:
        for p in reversed(processes):
            p.terminate()
            try:p.wait(timeout=5)
            except subprocess.TimeoutExpired:p.kill();p.wait()
        stop.set();thread.join();node.destroy_node();rclpy.shutdown()
        for f in logs:f.close()
if __name__=='__main__':main()
