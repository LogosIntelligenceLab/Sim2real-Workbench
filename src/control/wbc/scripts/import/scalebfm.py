"""Export the pinned ScaleBFM XL actor for the native G1 WBC (CPU, mode 7)."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import onnxruntime as ort
import torch
from torch import nn
import yaml

from public_models import ASSETS, SCALE, fetch

REVISION = 'abd6f17c02fe0baabc14709feb8d9ea4959aa621'
TRACK = f'https://raw.githubusercontent.com/zengweishuai/ScaleBFM/{REVISION}/ScaleTrack'
ARCHIVE = ASSETS / 'scalebfm/humanoid_transformer_xl'
DESTINATION = ASSETS / 'scalebfm-xl-22200'
LINUX = SCALE + '/compiled_checkpoint/humanoid_transformer_xl/linux'
FILES = {
    'model_22200.pt': (SCALE + '/checkpoint/humanoid_transformer_xl/model_22200.pt',
                       '8a7be5191de8bbcd3f7359615b935ea605ee47d8703135dc4202fa9eeefc1b2f'),
    'linux/mode_table.pt': (LINUX + '/mode_table.pt',
                            'fca11f2399bced32517b51c7f9dcf13c97117ca469b0b32e207d8f7d664fbde9'),
    'linux/model_22200_tensorrt_metadata.json': (LINUX + '/model_22200_tensorrt_metadata.json',
                                                '9be36a5db76dc0ed29e06ec4dbdcdcf75a6413001de5c8a6a358f286935c2902'),
    'onboard.py': (TRACK + '/scripts/pretrain/rsl_rl/play_export_check_humanoid_transformer_onboard.py',
                   'df14138699427ab602a83286efdd80277ed0e7ae81a70e26221375e1600eebe6'),
    'g1_29dof.xml': (TRACK + '/source/scaletrack/scaletrack/assets/robots/g1_29dof/g1_29dof.xml',
                     '3773fff8e969da20c9c76ad82666a08877be04f94676911d913f33e981149f4c'),
}


def load_release():
    for name, (url, digest) in FILES.items():
        fetch(ARCHIVE / name, url, digest)
    # The pinned script parses argv and imports TensorRT at module scope.
    # Load only its model and kinematics definitions, without running its CLI.
    path = ARCHIVE / 'onboard.py'
    tree = ast.parse(path.read_text())
    tree.body = [n for n in tree.body if isinstance(n, (ast.ClassDef, ast.FunctionDef))]
    namespace = dict(__name__='scale_onboard', torch=torch, nn=nn, ET=ET, np=np)
    exec(compile(tree, str(path), 'exec'), namespace)
    src = SimpleNamespace(**namespace)
    meta = json.loads((ARCHIVE / 'linux/model_22200_tensorrt_metadata.json').read_text())
    a = meta['policy_architecture']
    if (a['embedding_dim'], a['num_heads'], a['ff_dim'], a['num_layers']) != (384, 6, 384, 6):
        raise ValueError('Expected the ScaleBFM XL architecture')
    actor = src.HumanoidTransformer(a['prop_obs_dim'], a['action_dim'], a['output_dim'],
                                    a['embedding_dim'], a['num_heads'], a['ff_dim'], a['num_layers'])
    task = src.TaskEmbedder(task_obs_dim=a['task_obs_dim'], embedding_dim=a['embedding_dim'],
                            reduced_task_dim=a['reduced_task_dim'], hidden_dims=a['task_embedder_hidden_dims'])
    state = torch.load(ARCHIVE / 'model_22200.pt', weights_only=True, map_location='cpu')['model_state_dict']
    for prefix, module in [('actor.', actor), ('actor_task_embedder.', task)]:
        module.load_state_dict({k[len(prefix):]: v for k, v in state.items() if k.startswith(prefix)})
    modes = torch.load(ARCHIVE / 'linux/mode_table.pt', weights_only=True, map_location='cpu')
    masks = src.build_mode_mappings(modes, meta['mode_feature_dims'], meta['mode_mapping_with_time'])
    bodies, joints, parents, axes, translation, rotation = src.parse_xml(ARCHIVE / 'g1_29dof.xml')
    rotation = nn.functional.normalize(rotation)
    selected = [bodies.index(n) for n in meta['selected_body_names']]
    lab = [meta['joint_names'].index(n) for n in joints]
    if (meta['joint_names'] != meta['action_names'] or meta['history_buffer_size'] != 3
            or meta['future_idx'] != list(range(6)) or len(selected) != 14 or not modes[7].bool().all()):
        raise ValueError('Incompatible ScaleBFM contract')
    defaults = torch.tensor([meta['default_dof_pos']])
    scale = torch.tensor([meta['action_scale']])
    wrapper = src.HumanoidTransformerPolicyWrapperWithMode(
        actor, task, masks, modes, defaults, scale, 3, 6, translation, rotation, parents, axes,
        torch.tensor(selected), torch.tensor(lab)).eval()
    cfg = dict(contract='scalebfm_xl_22200_mode7', joint_names=meta['joint_names'],
               default_pos=meta['default_dof_pos'], kp=meta['stiffness'], kd=meta['damping'],
               selected=selected, links=[dict(joint=j, parent=p, axis=ax, position=t, rotation=r)
                   for j,p,ax,t,r in zip(lab, parents.tolist()[1:], axes.tolist(),
                                         translation.tolist(), rotation.tolist())])
    return wrapper, cfg


class Actor(nn.Module):
    """Keep the released weights, attention mask, control mode and PD decoding."""
    def __init__(self, policy):
        super().__init__()
        self.policy = policy

    def forward(self, proprio, actions, goals):
        p = self.policy
        state = p.prop_embedder(proprio.reshape(1, 3, 64))
        previous = p.action_embedder(actions.reshape(1, 3, 29)[:, 1:])
        tokens = torch.stack([state[:, 0], previous[:, 0], state[:, 1], previous[:, 1],
                              state[:, 2], p.empty_embedding[:, 0]], dim=1)
        masked = goals.reshape(1, 6, 253) * p.mode_mappings[7]
        task = p.task_embedder(torch.cat([masked, p.mode_vectors[7].expand(1, 6, -1)], dim=-1))
        for block in p.transformer_blocks:
            tokens = block(tokens, task, self_attn_mask=p.self_attn_mask)
        action = p.projection_head(p.final_norm(tokens)[:, -1])
        return action * p.action_scale + p.default_dof_pos, action


def export(destination):
    if destination.exists():
        raise FileExistsError(f'Refusing to overwrite {destination}')
    torch.set_num_threads(1)
    torch.backends.mha.set_fastpath_enabled(False)
    policy, cfg = load_release()
    actor = Actor(policy).eval()
    with tempfile.TemporaryDirectory(dir=destination.parent) as work:
        bundle = Path(work) / 'bundle'
        bundle.mkdir()
        graph = bundle / 'policy.onnx'
        rng = torch.Generator().manual_seed(22200)
        def sample():
            return tuple(torch.randn(1, n, generator=rng) for n in [192, 87, 1518])
        names = ['proprio', 'actions', 'goals']
        torch.onnx.export(actor, sample(), str(graph), opset_version=17, dynamo=False,
                          input_names=names, output_names=['target', 'action'])
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        session = ort.InferenceSession(str(graph), options, providers=['CPUExecutionProvider'])
        errors = []
        with torch.no_grad():
            for _ in range(16):
                inputs = sample()
                output = session.run(None, {n: x.numpy() for n,x in zip(names, inputs)})
                for actual, expected in zip(output, actor(*inputs)):
                    np.testing.assert_allclose(actual, expected.numpy(), atol=1e-4, rtol=0)
                    errors.append(float(np.max(np.abs(actual - expected.numpy()))))
        (bundle / 'policy.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False))
        source = dict(contract=cfg['contract'], inputs=FILES, torch=torch.__version__, onnxruntime=ort.__version__,
                      mode=7, reference_forcing=True, max_abs_error=max(errors),
                      reproduce='python src/control/wbc/scripts/import/scalebfm.py')
        (bundle / 'SOURCE.json').write_text(json.dumps(source, indent=2) + '\n')
        sums = ''.join(f'{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.name}\n'
                       for p in sorted(bundle.iterdir()))
        (bundle / 'SHA256SUMS.txt').write_text(sums)
        bundle.rename(destination)
        print(destination, 'max_abs_error', max(errors))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--destination', type=Path, default=DESTINATION)
    export(parser.parse_args().destination.resolve())
