"""A palm-contact pose must ignore only the requested hand-floor colliders."""
import json
from pathlib import Path
import subprocess
import sys
import numpy as np


def main(binary, directory):
    root=Path(directory)
    manifest=root/'checkpoints/umr-g1-smplh/manifest.json'
    if not manifest.is_file():return 77
    model=root/'src/core/description/models/g1/simulation/empty.xml'
    surface=[[0.,0.,1.]]*json.loads(manifest.read_text())['selected_surface_points']
    # Crouched double-palm contact: wrists penetrate the floor, feet do not.
    q=[.201234927,-.267315324,.184755566,.671914599,-.069035370,.126581252,.726458585,
       -2.530692543,-.022923114,.218755512,2.806208133,-.561656677,.066356891,
       -2.522519779,.191143038,.425954528,2.879533538,-.566948171,.242460605,
       -.221099757,-.026561806,.519999999,-.609144072,.173303519,-.086104067,
       1.341235720,-.349641682,.031452804,1.504086693,-.597902443,-.203206692,
       .031367084,1.277825681,.133353422,.077033785,-1.473832859]
    clearances=[]
    for ignore in (0,1):
        # Zero initial iterations inspects the pose without moving it.
        frames=[]
        for dz in (0.,-.02):
            pose=q.copy();pose[2]+=dz
            frames.append(json.dumps(dict(action='solve',qpos=pose,points=surface,normals=surface,reset=True)))
        result=subprocess.run([binary,str(manifest),str(model),'0','1',str(ignore)],
                              input='\n'.join(frames)+'\n',text=True,capture_output=True,check=True)
        clearances.append([json.loads(line)['floor_clearance'] for line in result.stdout.splitlines()])
    assert clearances[0][0]<-.01,clearances
    assert 0<=clearances[1][0]<.001,clearances
    assert clearances[1][1]<-.019,clearances
    print('Hand-floor exclusion preserves the foot-floor check:',clearances)
    arrays=manifest.parent/'reference_arrays.npz'
    if not arrays.is_file():return 77
    labels=np.load(arrays)['part_ids'].ravel()
    names=json.loads(manifest.read_text())['part_names']
    hand=np.isin(labels,[names.index(s+'Hand') for s in ('left','right')])
    foot=np.isin(labels,[names.index(s+'Foot') for s in ('left','right')])
    assert hand.any() and foot.any()
    for ignore_contact in (0,1):
        frames=[]
        for region in (hand,foot):
            points=np.array(surface);points[region,2]=-.02
            frames.append(json.dumps(dict(action='solve',qpos=q,points=points.tolist(),normals=surface,reset=True)))
        result=subprocess.run([binary,str(manifest),str(model),'0','1','0',str(ignore_contact)],
                              input='\n'.join(frames)+'\n',text=True,capture_output=True,check=True)
        values=[json.loads(line) for line in result.stdout.splitlines()]
        assert (values[0]['anchor_count']==0)==bool(ignore_contact),values
        assert values[1]['anchor_count']>0,values
        # Disabling the contact objective alone must not disable collision checks.
        assert values[0]['floor_clearance']==clearances[0][0],values
    print('Hand ground-contact exclusion removes hand anchors, retains foot anchors and independent collision checks')
    def linearize(points, weight):
        frame=dict(action='linearize',qpos=q,points=points,normals=surface)
        result=subprocess.run([binary,str(manifest),str(model),'0','1','1','1',str(weight)],
                              input=json.dumps(frame)+'\n',text=True,capture_output=True,check=True)
        return json.loads(result.stdout)
    points=np.array(linearize(surface,1)['robot_points'])
    displacement=np.array([.03,-.02,.04])
    points[hand]+=displacement
    ordinary=linearize(points.tolist(),1)
    weighted=linearize(points.tolist(),10)
    cost=lambda value:np.square(value['residual']).sum()
    pc=np.load(arrays)['point_costs'].ravel()
    expected=9*pc[hand].sum()*np.dot(displacement,displacement)
    np.testing.assert_allclose(cost(weighted)-cost(ordinary),expected,rtol=1e-10,atol=1e-10)
    np.testing.assert_array_equal(ordinary['inequalities'],weighted['inequalities'])
    print('Common hand point weight changes only the existing XYZ matching cost, without new floor constraints')
    return 0


if __name__=='__main__':sys.exit(main(*sys.argv[1:]))
