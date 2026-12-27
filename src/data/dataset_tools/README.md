# Dataset tools

`robot_dataset_tools` owns the compact LeRobot converter, raw data
audit and synchronized dataset playback. It can be installed independently of
the recorder, control policies, Workbench and hardware SDKs.

```bash
./install.sh dataset --tests
source .env
ctest --test-dir build/robot_dataset_tools --output-on-failure
.venv/bin/python scripts/collection/convert.py --help
.venv/bin/python -m robot_dataset_tools.lerobot_viewer /path/to/lerobot/dataset --port 8083
```

The [local conversion example](../../../docs/operations.md#本地导出与回放-g1-仿真片段)
uses `configs/local/<robot>/export.yaml` for the recorded robot when available,
otherwise the robot's [export configuration](../../../configs/robots/g1/export.yaml).
The [recorder](../recorder/README.md) provides structural MCAP verification
through `robot_recorder.verify_episode`. This package adds dataset quality checks,
filtering, export and visualization. The local conversion command lives in
[project scripts](../../../scripts/collection/).
The [conversion profiles](../../../configs/conversion/) apply sampling, selection and encoding
settings to that mapping. List them with `--profiles` and choose one with `--profile ID`.
Repeat `--episode episode_000001` to select multiple saved episodes in acquisition order.
Omitting the option includes all saved episodes. Use `--prompt "New instruction"` to
override the recorded task for this dataset only. The conversion report records
`source_episodes`, `conversion_profile` and the effective instruction.
Optional video columns require a usable sample in every output episode. The report's
`omitted_cameras` maps each skipped source to zero-based output episode indices
without usable frames. Export different camera setups separately to retain their unique views.

Pass `--output-dir /path/to/parent` to `scripts/collection/convert.py` to use an existing
writable folder. The converter creates `<dataset_name>` and `<dataset_name>.archive`
there. Omitting the option keeps the [Workbench defaults](../../workbench/README.md).

For another platform, pass the saved `collection.json` field `profile` to
`robot_dataset_tools.audit.inspect_bag(path, profile)`. It uses the stored robot ID,
asset and ordered joint names to validate canonical state, action and reference
messages. When the profile includes `hand_joints`, the audit also verifies each
recorded hand state, command and action against the saved side and joint order.
Older profiles without this field retain their original feedback checks.
The audit runs without the original robot or driver. Platform recordings use
`platform_compact_v1` with `/robot/state` or `/sim/robot/state` and the recorded
joint order. If both drivers report the same local joint name, its training
label and MJCF joint name use a `left_` or `right_` prefix. The archive retains
the original names for each side. The converter omits absent sides and checks speed availability at
the first hand sample of each episode. A position-only hand contributes no speed
columns. The default export still requires valid reference, control state and
head video. Original G1 collections retain their `g1_compact_v1` layout.

New native recordings preserve the actuator order in `motor_ids`. Non-legacy
LowState conversion uses `native_compact_v1` and requires this mapping. The
viewer checks the installed assembly, asset and joint names against the
recording. If unavailable, supply a matching MJCF via `--robot-model FILE.xml`. Keep
the conversion archive alongside the dataset or specify `--archive DIR`.
The offline renderer supports one hinge per moving link, mesh geometry and
simple primitive shapes. It approximates capsules with cylinders.
To show human
fingers, supply a licensed SMPL-H model via `--human-model FILE.npz` or
`ROBOT_SMPLH_MODEL`. Tests verify message mapping, missing input handling,
video and table consistency, and geometry for both G1 assemblies.
