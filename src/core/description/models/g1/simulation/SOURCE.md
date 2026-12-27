# G1 + Revo2 simulation assets

`empty.xml` and `scene_001.xml` are derived MJCF scene snapshots of the legacy
`sim2real.sim_env.utils.mjcf.load_sim_model(G1_CFG, enable_hands=True)`
model for the two Workbench scenes. The body model comes from the pinned
`elijahgalahad/g1_xmls` snapshot `1c1d082f299126b9272e81c04121ff347c97fa8f`
recorded in `src/core/description/models/g1/SOURCE.md`. The Revo2 hand bodies,
meshes, servos, and equality couplings come from Unitree's pinned BrainCo
hand URDF revision `5994d4faef0a9cadd3287f8de0199a67eeb2a259`.
The upstream BSD license is in `../LICENSE`.

The installed scenes share meshes with ../body/meshes/ and ../hand/meshes/.
SHA256SUMS.txt covers the two derived XML files. The source meshes are
covered by ../SHA256SUMS.json.

The simulator scene test checks the published XML digests, joint and actuator
layout, and finite motion over a short physics trajectory using MuJoCo.

Hand servo values match the legacy simulation choices (kp=3, kv=0.08,
armature=0.001, damping=0.02). These are not measured hardware parameters.

The native Simulator retains the shared asset armatures, inertias, and effort
limits for every policy. It uses a 0.005 s timestep and `implicitfast`, and
represents commanded PD as affine actuator forces so damping is integrated
implicitly. Policy bundles do not override robot dynamics. The inherited
13/15 asset is a pinned deployment approximation, not a complete numerical
match to the latest official mode 15 URDF.
