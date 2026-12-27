# Recorder

`robot_recorder` writes raw ROS recordings, manages episodes and verifies saved
MCAP files. Workbench manages processes. Reference and WBC publish their
messages independently.

## Standalone install

From the workspace root, `./install.sh recording --tests` builds the native recorder
and installs the Python MCAP readback tools. This profile includes the `unitree_hg`
ROS messages and has no device SDK, inference, video encoder or viewer dependency.
The recorder package itself does not depend on any vendor-specific message package.
Install the ROS types used by your chosen profile. Optional `--voice-prompts` uses
the local [voice service](../../hardware/voice/README.md).
Use [dataset tools](../dataset_tools/README.md) for LeRobot export, audit and offline playback.

```bash
source .env
ctest --test-dir build/robot_recorder --output-on-failure
```

## Native collection

`episode_recorder` uses `rosbag2_cpp` to write MCAP. It keeps subscriptions alive
between Episodes, caches retained device metadata, and supports start, save,
discard and resume. Workbench uses [the local recording profile](../../../configs/README.md#采集方案)
at `configs/local/<robot>/recorder.yaml` when present, falling back to the robot template.
Standalone commands use the explicit `--config` path. Assembly selection filters
`requires_hands` topics. Stopping an active Episode saves it. EOF, SIGINT and SIGTERM
also close a collection while it waits for the next Episode. For interrupted
collections see [offline recovery](../../../docs/skills/sim2real/references/recorder.md#中断后恢复).
Readback, audit
and export validate collected messages separately.

### Registered platforms

Set `robot` to the registered ID. Define common `topics` once and use `simulator`
for topic aliases. Add target-specific topics and input rules under `targets.robot`
and `targets.simulator`. Workbench uses the same file's `profiles` for filtering.
To inspect the selected topic list before hardware binding or preset filtering, run

```bash
ros2 run robot_recorder episode_recorder --config configs/robots/g1/recorder.yaml \
  --target simulator --input-source vr --body-only --print-profile
```

See [Demo Bot](../../hardware/examples/demo_bot/configs/recorder.yaml) for a standard platform.
By default only `/robot/state` or `/sim/robot/state` is required, using
`robot_interfaces/msg/RobotState` in declared joint order. Reference, actions,
control status and the head camera are optional. These profiles accept
`--input-source state` (default), `vr`, `body` or, in simulation, `file`.
The G1 `vr` profile records the robot reference and hand controllers. Use a new collection when changing input contracts. When resuming an older collection, the retired optional SMPL channel may be absent from the new profile. Required channels and input identities must still match.

The supplied profiles require `/human/body_input` for standard body input and `/robot/reference` for file input.

Pass `--robot ID` or set `SIM2REAL_ROBOT` to select the registered layout.
Use `--hand ID` for a registered hand or `--body-only` for a bare body.
Workbench and the standalone recorder expand hand topics for configured sides.
An idle recorder may start before devices are online. Each hardware episode start
checks the live capabilities and status against the selected assembly, including
when triggered by the headset. A failed check leaves the recorder idle for retry.
State, driver info and status are required on hardware. Capabilities, telemetry,
tactile frames and control events are captured when published.
The recorder stores the selected asset, body joint order, hand ID, driver and per-side joint names.
This prevents resuming a collection under another platform's layout. Isolate each
robot in its own ROS domain and set `ros_domain_id` in the profile to match.
The recorder writes raw CDR messages. Use the dataset audit to inspect the
actual recorded joint names and source identity before using the data.

### Unitree profiles

Use `--target robot` for hardware or `--target simulator` for simulation with [G1](../../../configs/robots/g1/recorder.yaml).
The head camera, robot/reference/control streams and selected hand feedback
are required. Wrist cameras are optional. Pass
`--body-only` to omit hand channels and `--input-source` to select `vr` (default), `body`,
or `file`. File input is simulation only.
The VR profile enables controller shortcuts using the configured `VrInput` topic.
For standard body input, publish [HumanBodyInput](../../motion/human_input/README.md)
on `/human/body_input`. For a custom topic, use the same name in the profile and
Reference's `--body-topic`. Keep the topic required and preserve its message type.
The effective profile saved with each collection contains only the selected
topics. A fixed `input_source` in an existing profile must still match the CLI.

File input through the full Reference node records `/robot/reference`,
state, actions, control status and head images. Planner replay uses the same reference topic.

Workbench runs `robot_recorder.verify_episode` on demand. It reads the saved
collection profile and each MCAP part, checks available CRCs, message counts
against rosbag metadata, declared types, CDR encoding and topic coverage.
Missing optional topics are reported separately. This read-only check leaves
the manifests unchanged. Payload semantics and timing require further audit
or export validation.

Resume compatibility allows the known human/wrist requirement relaxations and
adding the optional retained `/reference/status` (or `/sim/reference/status`)
diagnostic stream. Older Episodes remain intact; new Episodes include available
mode status. Message-type, assembly and other profile changes still block resume.

```bash
source .env
ros2 run robot_recorder episode_recorder --help
```

## Validation

```bash
./install.sh simulation --tests
source .env
ctest --test-dir build/robot_recorder --output-on-failure
ctest --test-dir build/robot_workbench -R workbench_planner_selection --output-on-failure
```

Tests include a separate two-joint robot with an isolated voice service, offline
MCAP state readback, retained QoS, profile compatibility and split MCAP files.
`workbench_planner_selection` exercises real Planner-to-MCAP recording in an
isolated ROS domain without opening robot I/O.

Runtime instances may use different ROS domains. Recorder profiles retain the actual domain;
Workbench generates an instance-local profile for the selected target, assembly, input and recording preset.
Raw profile auditing accepts domains 0–232 and retains explicit topic/type validation.
G1's default profile and domain remain unchanged.
