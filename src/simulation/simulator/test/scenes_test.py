"""Check the pinned G1 scenes and their shared robot layout without a controller."""

import hashlib
from robot_description import MODELS

import mujoco
import numpy as np

ASSETS = MODELS / "g1/simulation"


def main():
    checksums = {name: digest for digest, name in
                 (line.split() for line in (ASSETS / "SHA256SUMS.txt").read_text().splitlines())}
    layouts = []
    for name, dims in [("empty.xml", (58, 57, 41)), ("scene_001.xml", (65, 63, 41))]:
        scene = ASSETS / name
        assert hashlib.sha256(scene.read_bytes()).hexdigest() == checksums[name], name
        model = mujoco.MjModel.from_xml_path(str(scene))
        assert (model.nq, model.nv, model.nu) == dims
        assert model.camera("head_rgb").id >= 0
        layouts.append([(model.actuator(i).name, model.joint(int(model.actuator_trnid[i, 0])).name)
                        for i in range(model.nu)])
        model.opt.timestep = 0.005
        data = mujoco.MjData(model)
        mujoco.mj_step(model, data, nstep=50)
        assert np.isclose(data.time, 0.25)
        assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
    assert layouts[0] == layouts[1]


if __name__ == "__main__":
    main()
