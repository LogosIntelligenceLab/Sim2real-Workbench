import {execFileSync} from 'node:child_process';
import examples from '../../examples/g1/presets.json' with { type: 'json' };

// Build the mocked API from the same profile documents as the real selectors.
const profiles=JSON.parse(execFileSync('python3',['-c',`
import json,yaml
from pathlib import Path
base=Path('../../../configs/robots/g1')
def read(path):
    return yaml.safe_load(path.read_text()).get('workbench',{})
def group(name):
    return {p.name:read(p) for p in sorted((base/name).iterdir()) if p.suffix in ('.json','.yaml','.yml')}
planner=group('planner')
planner['replay.yaml']=read(Path('../../motion/planner/examples/g1/replay.yaml'))
print(json.dumps(dict(policies=group('wbc'),planner=planner,retarget=group('retarget'),inference=group('inference'))))
`],{encoding:'utf8'}));
export default {
  ...profiles, presets:examples.presets,
  inputs:{vr:{label:'PICO',pico_guide:true},body:{label:'标准人体 · ROS'},...examples.inputs},
};
