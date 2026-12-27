"""Small file helpers shared by the native Workbench and Python exporter."""
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import stat
import tempfile
import time


def read_json(path: Path, default=None):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return default


def atomic_json(path: Path, value, *, mode=None):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=f'.{path.name}.', dir=path.parent)
    try:
        with os.fdopen(fd, 'w') as output:
            json.dump(value, output, ensure_ascii=False)
            output.flush()
            if mode is not None:
                os.fchmod(output.fileno(), mode & 0o777)
            os.fsync(output.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def source_snapshot(source: Path) -> tuple:
    files = []
    for directory, dirs, names in os.walk(source):
        for name in (*dirs, *names):
            path = Path(directory) / name
            info = path.lstat()
            if not (stat.S_ISDIR(info.st_mode) or stat.S_ISREG(info.st_mode)):
                raise ValueError(f"采集目录包含符号链接或特殊文件：{path}")
            if stat.S_ISREG(info.st_mode):
                files.append((str(path.relative_to(source)), info.st_size, info.st_mtime_ns))
    return tuple(sorted(files))


@contextmanager
def locked_source(source: Path):
    descriptor = os.open(source, os.O_RDONLY | os.O_DIRECTORY)
    try:
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError("采集目录正在使用，请先停止采集或等待其他转换完成") from exc
        yield
    finally:
        os.close(descriptor)


def recover_collection(source: Path):
    """Explicitly finalize a verified, abandoned session. Never rewrite a bag."""
    from robot_recorder.verify_episode import check_interrupted
    source = Path(source).expanduser().absolute()
    if source.resolve(strict=True) != source or '.deleted-episodes' in source.parts:
        raise ValueError('请选择实际采集目录')
    with locked_source(source):
        source_snapshot(source)
        manifest = source/'collection.json'
        collection = read_json(manifest, {})
        check_interrupted(source, collection, verify_bags=True)
        now = time.time_ns()
        collection.setdefault('events', []).append(dict(kind='recovered', unix_ns=now))
        collection.update(phase='stopped', updated_unix_ns=now)
        atomic_json(manifest, collection, mode=manifest.stat().st_mode)
        return dict(phase='stopped', saved_count=collection['saved_count'])
