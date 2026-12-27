"""Construct model-free 50 Hz Planner trajectories for integration tests."""
from pathlib import Path

import yaml


def standing(root):
    path = root / 'src/motion/planner/examples/g1/standing.txt'
    _, names, row, *_ = path.read_text().splitlines()
    return names, list(map(float, row.split()))


def replay(root, directory, *, count=900, dx=0., hybrid=False):
    config = yaml.safe_load((root / 'src/motion/planner/examples/g1/replay.yaml').read_text())
    names, seed = standing(root)
    path = Path(directory) / 'test.motion'
    with path.open('w') as output:
        print(config['backend'], 50, count, file=output)
        print(names, file=output)
        for i in range(count):
            row = seed.copy()
            row[29] += i * dx
            print(*row, file=output)
    config.update(artifact=str(path.resolve()), planner_only=False, allow_hybrid=hybrid)
    profile = path.with_suffix('.yaml')
    profile.write_text(yaml.safe_dump(config))
    return profile
