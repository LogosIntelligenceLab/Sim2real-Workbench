# G1 model assets

`body/g1_mocap_29dof.xml` and its referenced meshes come from General Motion
Retargeting's `assets/unitree_g1`. They retain the original filenames and bytes.
The Unitree BSD 3-Clause license is included in `LICENSE`.

`body/g1-mode_13_15.xml` is the original G1 policy FK model from
`elijahgalahad/g1_xmls`, snapshot `1c1d082f299126b9272e81c04121ff347c97fa8f`.
It uses the same copied Unitree mesh bytes under `body/meshes/` and is kept
separate so the migrated WBC computes the same reference poses as the original deployment
without downloading a model at startup.

`hand/revo2.xml` and its referenced meshes come from the original
`sim2real/hands/assets`. That asset was independently converted from Unitree's
G1 BrainCo hand URDF. See [simulation provenance](simulation/SOURCE.md) for the upstream revision.

Only source meshes referenced by these models are included. `SHA256SUMS.json`
records the original body and hand model and mesh contents. The assets are installed once by
the `robot_description` package and used through its ROS package share path.

`simulation/empty.xml` and `simulation/scene_001.xml` are derived, expanded
scene snapshots for the C++ simulator. They reuse the body and hand meshes
above and retain the old simulator's actuators, contact rules, cameras, floor,
and scene objects. See `simulation/SOURCE.md` for provenance and parity tests.
