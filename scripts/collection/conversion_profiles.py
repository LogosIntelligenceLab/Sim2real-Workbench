"""Named conversion settings applied on top of the recorded robot's feature mapping."""
from pathlib import Path
import re

import yaml


DEFAULT = 'lerobot_default'
_ID = re.compile(r'[a-z][a-z0-9_]{0,63}')


def read_profile(root, name):
    if not isinstance(name, str) or not _ID.fullmatch(name):
        raise ValueError('无效的转换配置')
    path = Path(root)/'configs/conversion'/(name+'.yaml')
    if path.is_symlink() or not path.is_file():
        raise ValueError('转换配置不存在')
    spec = yaml.safe_load(path.read_text())
    if (not isinstance(spec, dict) or set(spec) != {'label', 'workers', 'settings'}
            or not isinstance(spec['label'], dict)
            or not all(isinstance(spec['label'].get(lang), str) and spec['label'][lang].strip()
                       for lang in ('zh-CN', 'en'))
            or type(spec['workers']) is not int or not 1 <= spec['workers'] <= 32
            or not isinstance(spec['settings'], dict)
            or set(spec['settings']) - {'fps', 'max_age_s', 'image_size', 'selection', 'outputs', 'video'}):
        raise ValueError('无效的转换配置')
    return spec


def catalog(root):
    names = sorted(path.stem for path in (Path(root)/'configs/conversion').glob('*.yaml'))
    if DEFAULT not in names:
        raise ValueError('转换配置不存在')
    return {'default': DEFAULT, 'profiles': {name: read_profile(root, name)['label'] for name in names}}
