"""Give selection tests a private config tree, even if the process is killed."""
import shutil
import yaml


def config_workspace(root, base):
    workspace = base / 'workspace'
    shutil.copytree(root / 'configs', workspace / 'configs', symlinks=True,
                    ignore=shutil.ignore_patterns('local'))
    for name in ('.env', '.venv', 'install', 'scripts', 'src', 'checkpoints'):
        (workspace / name).symlink_to(root / name)
    return workspace


def enable_body_input(workspace, **options):
    path = workspace / 'configs/robots/g1/robot.yaml'
    config = yaml.safe_load(path.read_text())
    config['workbench']['inputs']['body'] = {'label': 'Motion capture', **options}
    path.write_text(yaml.safe_dump(config, allow_unicode=True))
