"""Shared validation for conversion instructions and dataset directory names."""
from datetime import datetime
import re


def validate_instruction(instruction):
    if not isinstance(instruction, str) or not instruction.strip():
        raise ValueError('转换时必须填写 task instruction，不能留空')
    instruction = instruction.strip()
    if len(instruction) > 2000 or '\0' in instruction:
        raise ValueError('task instruction 最长 2000 字符，不能包含空字符')
    return instruction


def validate_dataset_name(name):
    if not isinstance(name, str) or len(name) > 96 or not re.fullmatch(
        r'[A-Za-z0-9][A-Za-z0-9_-]*_[0-9]{8}', name
    ):
        raise ValueError('数据集名称必须为 {task}_{YYYYMMDD}，例如 fold_towel_20261020；任务名仅支持字母、数字、下划线和连字符')
    try:
        datetime.strptime(name.rsplit('_', 1)[1], '%Y%m%d')
    except ValueError as exc:
        raise ValueError('数据集名称中的日期必须是有效的 YYYYMMDD 日期') from exc
    return name


def selected_paths(collection, names=None):
    """Validate explicit membership and keep acquisition order, even for a sparse selection."""
    paths = collection.get('episodes')
    if (not isinstance(paths, list) or not paths or
            any(not isinstance(path, str) or not re.fullmatch(r'episodes/episode_[0-9]+', path)
                for path in paths) or len(set(paths)) != len(paths)):
        raise ValueError('采集目录没有有效的已保存 Episode')
    if names is None:
        return paths
    if (not isinstance(names, list) or not names or
            any(not isinstance(name, str) for name in names) or len(set(names)) != len(names)):
        raise ValueError('请选择有效且不重复的片段')
    selected = {'episodes/' + name for name in names}
    if not selected.issubset(paths):
        raise ValueError('所选片段已变化，请重新选择')
    return [path for path in paths if path in selected]
