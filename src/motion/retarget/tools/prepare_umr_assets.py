#!/usr/bin/env python3
"""Offline SMPL-H/robot correspondence preparation; never imported at deployment.

Calls the pinned upstream UMR trainer unchanged. The adapter supplies a neutral
SMPL-H template, robot visual surface and explicit skinning-based source regions.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
UPSTREAM = json.loads((ROOT / 'src/motion/retarget/vendor/umr/SOURCE.json').read_text())


def verify_source(directory):
    """Validate the upstream files used by this adapter before importing UMR."""
    for name, expected in UPSTREAM['sha256'].items():
        path = directory / name
        if not path.is_file() or sha(path) != expected:
            raise ValueError(f"Missing or mismatched UMR source: {path}. Use {UPSTREAM['commit']}")


# SMPL-H x=left,y=up,z=forward -> robot x=forward,y=left,z=up.
SMPL_TO_ROBOT = np.array([[0.,0.,1.],[1.,0.,0.],[0.,1.,0.]])
PARTS = ['hips','leftUpLeg','rightUpLeg','torso','leftLeg','rightLeg','torso',
         'leftFoot','rightFoot','torso','leftFoot','rightFoot','head',
         'leftShoulder','rightShoulder','head','leftArm','rightArm',
         'leftForeArm','rightForeArm','leftHand','rightHand'] + ['leftHand']*15 + ['rightHand']*15


def sample_surface(*args, **kwargs):
    import build_correspondence_ae_dataset as surface_dataset

    # Bound the pure-triangle ray backend's temporary memory on ARM. Keep the
    # upstream sampling/filtering algorithm unchanged; this adapter is offline
    # and single-threaded.
    original=surface_dataset.exterior_surface_mask
    def bounded_mask(*values, **options):
        options['chunk_size']=128
        return original(*values,**options)
    surface_dataset.exterior_surface_mask=bounded_mask
    try:
        return surface_dataset.sample_surface(*args,**kwargs)
    finally:
        surface_dataset.exterior_surface_mask=original


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def human_template(path, arm_scale=1.):
    """Bake the same rest-shape deformation as native Smplh into training assets."""
    if not np.isfinite(arm_scale) or not 1. <= arm_scale <= 1.5:
        raise ValueError('template arm scale must be in [1, 1.5]')
    with np.load(path, allow_pickle=False) as a:
        v=a['v_template'].copy();f=a['f'].copy();w=a['weights'].copy()
        joints=a['J_regressor']@v
        parents=a['kintree_table'][0].astype(np.int32);parents[0]=-1
        posedirs=a['posedirs'].reshape(len(v)*3,-1).copy()
    if arm_scale != 1.:
        original=joints.copy();stretch=np.tile(np.eye(3),(len(joints),1,1))
        for j in range(1,len(joints)):
            p=parents[j];scale=arm_scale if j in (18,19,20,21) else 1.
            joints[j]=joints[p]+scale*(original[j]-original[p])
        for j in (16,17,18,19):
            axis=original[j+2]-original[j];axis/=np.linalg.norm(axis)
            stretch[j]+=(arm_scale-1.)*np.outer(axis,axis)
        delta=stretch-np.eye(3)
        offsets=np.zeros_like(v)
        differential=np.tile(np.eye(3),(len(v),1,1))
        for j in range(len(joints)):
            offsets+=w[:,j,None]*(joints[j]-original[j]+(v-original[j])@delta[j].T)
            differential+=w[:,j,None,None]*delta[j]
        v+=offsets
        posedirs=np.einsum('vij,vjk->vik',differential,posedirs.reshape(len(v),3,-1)).reshape(len(v)*3,-1)
    return v,f,w,joints,parents,posedirs


def robot_asset_checksums(model_path):
    """Bind correspondences to the exact meshes named by this physical MJCF."""
    model_path=Path(model_path).resolve()
    result={}
    visited=set()
    def visit(path):
        path=path.resolve()
        if path in visited:
            return
        visited.add(path)
        if path!=model_path:
            result[os.path.relpath(path,model_path.parent)]=sha(path)
        tree=ET.parse(path)
        compiler=tree.getroot().find('compiler')
        meshdir=compiler.get('meshdir','') if compiler is not None else ''
        for mesh in tree.getroot().iter('mesh'):
            if mesh.get('file'):
                asset=(path.parent/meshdir/mesh.get('file')).resolve()
                result[os.path.relpath(asset,model_path.parent)]=sha(asset)
        for include in tree.getroot().iter('include'):
            visit(path.parent/include.attrib['file'])
    visit(model_path)
    return result


def robot_surface(model_path, config):
    import mujoco
    import trimesh
    from mujoco_geom_surface import geom_local_mesh, surface_geom_ids

    m = mujoco.MjModel.from_xml_path(str(model_path))
    d = mujoco.MjData(m)
    for name, value in config['tpose_qpos'].items():
        j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
        if j < 0: raise ValueError('Missing T-pose joint: '+name)
        d.qpos[m.jnt_qposadr[j]] = value
    mujoco.mj_forward(m,d)
    center_id = mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,config.get('center_body','waist_yaw_link'))
    if center_id < 0: raise ValueError('Missing UMR surface center body')
    center = d.xpos[center_id].copy()
    vertices, faces, face_geom, local_vertices = [], [], [], {}
    nv = 0
    for gid in surface_geom_ids(m,config.get('surface_policy','auto')):
        v,f = geom_local_mesh(m,int(gid))
        R = d.geom_xmat[gid].reshape(3,3)
        world = v@R.T+d.geom_xpos[gid]
        vertices.append(world);faces.append(f+nv);face_geom.extend([int(gid)]*len(f))
        local_vertices[int(gid)] = v
        nv += len(v)
    mesh = trimesh.Trimesh(np.concatenate(vertices),np.concatenate(faces),process=False)
    return m,d,mesh,np.array(face_geom),center


def build(args, config):
    output=args.output; output.mkdir(parents=True,exist_ok=True)
    v,f,_,j,_,_=human_template(args.human_model,args.template_arm_scale)
    _,_,robot,_,center=robot_surface(args.robot_model,config)
    source=v-j[3]
    target=(robot.vertices-center)@SMPL_TO_ROBOT
    # normal_occlusion is an upstream-supported exterior filter with a CPU
    # ray backend; Embree wheels are not available for this aarch64 host.
    print('Sampling human surface',flush=True)
    hp,hf=sample_surface(source,f,args.points,0,oversample_ratio=4)
    print('Sampling robot exterior surface',flush=True)
    rp,rf=sample_surface(target,robot.faces,args.points,1,oversample_ratio=2,
                         exterior_only=True,exterior_method='normal_occlusion')
    np.savez_compressed(output/'dataset.npz',names=np.array(['smplh_neutral',config.get('sample_name','unitree_g1')]),
        points=np.stack([hp,rp]),root_offsets=np.stack([j[3],center]),
        center_modes=np.array(['spine1','body:'+config.get('center_body','waist_yaw_link')]),
        mesh_vertices_0=source,mesh_faces_0=f,sample_face_ids_0=hf,
        mesh_vertices_1=target,mesh_faces_1=robot.faces,sample_face_ids_1=rf,
        robot_exterior_surface=True,robot_exterior_method='normal_occlusion')
    print('Dataset ready',flush=True)


def train(args):
    cmd=[sys.executable,'-u',str(args.umr_source/'scripts/train_correspondence_template_residual_ae.py'),
        '--data',str(args.output/'dataset.npz'),'--out-dir',str(args.output/'training'),
        '--template-name','smplh_neutral','--num-points',str(args.points),
        '--epochs',str(args.epochs),'--batch-size','2','--device',args.device,
        '--normalize','per_sample_height','--edge-graph','geodesic','--edge-k','32',
        '--chamfer-weight','1','--repulsion-weight','.002','--repulsion-radius','.035',
        '--edge-weight','.4','--residual-weight','0','--log-every','25','--seed','0']
    (args.output/'training_command.json').write_text(json.dumps(cmd,indent=2)+'\n')
    subprocess.run(cmd,check=True)


def export(args, config):
    import trimesh
    from retarget_body_segment_surface import BODY_SEGMENT_SURFACE_COST_CONFIG_17 as COSTS
    from surface_sampling import _farthest_point_indices

    out=args.output
    v,f,w,J,parents,posedirs=human_template(args.human_model,args.template_arm_scale)
    with np.load(out/'training/correspondence_slots_final.npz',allow_pickle=False) as s:
        names=s['names'].tolist();source_points=s['template_points']+J[3]
        robot_slots=s['reconstructed_slots'][names.index(config.get('sample_name','unitree_g1'))]
    human=trimesh.Trimesh(v,f,process=False)
    _,_,source_faces=trimesh.proximity.closest_point(human,source_points)
    triangles=v[f[source_faces]]
    bary=trimesh.triangles.points_to_barycentric(triangles,source_points)
    bary=np.maximum(bary,0);bary/=bary.sum(axis=1,keepdims=True)
    slot_weights=np.sum(w[f[source_faces]]*bary[:,:,None],axis=1)
    labels=np.array(PARTS)[slot_weights.argmax(axis=1)]
    selected=[]
    for part,cost in COSTS.items():
        ids=np.flatnonzero(labels==part)
        if not len(ids):continue
        count=min(len(ids),cost['sample_slots'])
        selected.extend(ids[_farthest_point_indices(source_points[ids],count,0)].tolist())
    selected=np.array(sorted(selected),np.int32)
    source_faces=source_faces[selected];bary=bary[selected];labels=labels[selected]
    m,d,robot,face_geom,center=robot_surface(args.robot_model,config)
    robot_points=robot_slots[selected]@SMPL_TO_ROBOT.T+center
    projected,dist,robot_faces=trimesh.proximity.closest_point(robot,robot_points)
    geoms=face_geom[robot_faces]
    local_points=np.empty_like(projected);local_normals=np.empty_like(projected)
    normal_coeff=np.empty_like(projected)
    for k,(gid,face) in enumerate(zip(geoms,robot_faces)):
        R=d.geom_xmat[gid].reshape(3,3)
        local_points[k]=(projected[k]-d.geom_xpos[gid])@R
        n=robot.face_normals[face]
        local_normals[k]=n@R
        tri=v[f[source_faces[k]]]
        e1=tri[1]-tri[0];e1/=np.linalg.norm(e1)
        n0=np.cross(tri[1]-tri[0],tri[2]-tri[0]);n0/=np.linalg.norm(n0)
        basis=np.stack([e1,np.cross(n0,e1),n0],axis=1)
        normal_coeff[k]=basis.T@(SMPL_TO_ROBOT.T@n)
    part_names=list(COSTS)
    part_ids=np.array([part_names.index(x) for x in labels],np.int32)
    arrays={'vertices':v.astype('<f4'),'joints':J.astype('<f4'),'parents':parents.astype('<i4'),
        'weights':w.astype('<f4'),'posedirs':posedirs.astype('<f4'),
        'source_faces':f[source_faces].astype('<i4'),'source_bary':bary.astype('<f4'),
        'normal_coeff':normal_coeff.astype('<f4'),'robot_geoms':geoms.astype('<i4'),
        'robot_points':local_points.astype('<f4'),'robot_normals':local_normals.astype('<f4'),
        'part_ids':part_ids.astype('<i4'),
        'point_costs':np.array([COSTS[x]['point_cost'] for x in labels],'<f4'),
        'normal_costs':np.array([COSTS[x]['normal_cost'] for x in labels],'<f4')}
    blocks={};offset=0
    with (out/'assets.bin').open('wb') as stream:
        for name,value in arrays.items():
            value=np.ascontiguousarray(value);data=value.tobytes();stream.write(data)
            blocks[name]={'offset':offset,'shape':list(value.shape),'dtype':str(value.dtype)}
            offset+=len(data)
    height=float(np.ptp(v[:,1]));leg=float(np.mean([np.linalg.norm(J[a]-J[b])+np.linalg.norm(J[b]-J[c]) for a,b,c in [(1,4,7),(2,5,8)]]))
    manifest={'format':'sim2real_umr_smplh_v1','arrays':blocks,'bytes':offset,'asset_sha256':sha(out/'assets.bin'),
        'human_model_sha256':sha(args.human_model),'upstream_commit':UPSTREAM['commit'],
        'robot_height_m':float(np.ptp(robot.vertices[:,2])),
        'template_height_m':height,'template_leg_length_m':leg,'template_betas':'zero',
        'template_arm_scale':args.template_arm_scale,
        'source_frame':'SMPL-H Y-up; PICO adapter supplies matching local rotations',
        'source_segmentation':'dominant_SMPLH_skinning_17','part_names':part_names,
        'robot_model_sha256':sha(args.robot_model),'robot_model':str(args.robot_model.resolve()),
        'robot_asset_sha256':robot_asset_checksums(args.robot_model),
        'robot_joint_names':config['joint_names'],
        **({'lower_body_joint_names':config['lower_body_joint_names']} if 'lower_body_joint_names' in config else {}),
        'tpose_qpos':config['tpose_qpos'],
        'sampling':{'points':args.points,'robot_exterior_method':'normal_occlusion',
                    'robot_surface_policy':config.get('surface_policy','auto')},
        'selected_surface_points':len(selected),'robot_projection_mean_m':float(dist.mean()),
        'robot_projection_max_m':float(dist.max()),'joint_limits':config['joint_limits']}
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    np.savez_compressed(out/'reference_arrays.npz',**arrays)
    provenance={'repository':UPSTREAM['repository'],
        'upstream_commit':manifest['upstream_commit'],
        'human_model':str(args.human_model.resolve()),'human_model_sha256':sha(args.human_model),
        'human_model_license':'Existing user-provided SMPL-H asset; not redistributed in Git',
        'robot_model':str(args.robot_model.resolve()),'robot_model_sha256':sha(args.robot_model),
        'prepare_script_sha256':sha(Path(__file__)),
        'dataset_sha256':sha(out/'dataset.npz') if (out/'dataset.npz').exists() else None,
        'correspondence_sha256':sha(out/'training/correspondence_slots_final.npz'),
        'asset_sha256':manifest['asset_sha256'],'template_betas':'zero',
        'template_arm_scale':args.template_arm_scale,
        'template_height_m':height,'robot_exterior_method':'normal_occlusion',
        'robot_surface_policy':config.get('surface_policy','auto')}
    reuse=out/'sampling_reuse.json'
    if reuse.exists():provenance['sampling_reuse']=json.loads(reuse.read_text())
    command=out/'training_command.json'
    if command.exists():provenance['training_command']=json.loads(command.read_text())
    environment=out/'training_environment.json'
    if environment.exists():provenance['training_environment']=json.loads(environment.read_text())
    checkpoint=out/'training/checkpoint-final.pt'
    if checkpoint.exists():provenance['checkpoint_sha256']=sha(checkpoint)
    (out/'SOURCE.json').write_text(json.dumps(provenance,indent=2)+'\n')
    (out/'SHA256SUMS.txt').write_text(''.join(sha(out/name)+'  '+name+'\n' for name in ['assets.bin','manifest.json','SOURCE.json']))
    print(json.dumps({k:manifest[k] for k in ['selected_surface_points','template_height_m','template_leg_length_m','robot_projection_mean_m','robot_projection_max_m']}),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--umr-source',type=Path,required=True,
                   help=f"External UMR checkout at {UPSTREAM['commit']}")
    p.add_argument('--robot-config',type=Path,help='Explicit robot surface/T-pose descriptor; default preserves the G1 asset recipe')
    p.add_argument('--human-model',type=Path,required=True)
    p.add_argument('--robot-model',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--stage',choices=['all','build','train','export'],default='all')
    p.add_argument('--points',type=int,default=4096)
    p.add_argument('--epochs',type=int,default=500)
    p.add_argument('--device',default='cpu')
    p.add_argument('--template-arm-scale',type=float,default=1.)
    p.add_argument('--robot-surface-policy',choices=['auto','mesh_no_floor'],default='auto',
                   help='mesh_no_floor includes collision-enabled Revo2 hand meshes')
    a=p.parse_args()
    a.umr_source=a.umr_source.resolve()
    verify_source(a.umr_source)
    import torch  # Load the Torch OpenMP runtime before MuJoCo on aarch64.
    sys.path.insert(0, str(a.umr_source/'scripts'))
    with (ROOT/'configs/robots/g1/retarget/gmr.json').open() as h:old=json.load(h)
    example=json.loads((a.umr_source/'robot_configs/humanoid_retarget_unitree_g1_example.json').read_text())['robot']
    limits={name:[float(x) if np.isfinite(float(x)) else None for x in pair]
            for name,pair in example['joint_limits'].items()}
    config={'tpose_qpos':example['tpose_qpos'],'joint_limits':limits,'joint_names':old['reference_joint_names'],
            'surface_policy':a.robot_surface_policy}
    if a.robot_config:
        config=json.loads(a.robot_config.read_text())
        config['surface_policy']=a.robot_surface_policy
    for name,fn in [('build',lambda:build(a,config)),('train',lambda:train(a)),('export',lambda:export(a,config))]:
        if a.stage in ['all',name]:fn()

if __name__=='__main__':main()
