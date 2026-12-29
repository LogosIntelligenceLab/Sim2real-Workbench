# Workbench operator guide

**English** · [简体中文](workbench.zh-CN.md) · [Back to Sim2Real](../README.md)

In Workbench, select **?** in the top bar to open this guide.

[Prepare devices](#prepare-devices) · [Capture workflow](#capture-workflow) · [Verify and convert](#verify-and-convert) · [VR shortcuts](#vr-shortcuts)

## Prepare devices

This guide uses a G1 with PICO controllers. Check the robot model, hands and target (**Sim** or **Real**) in the top bar. Turn on the headset, both controllers and both ankle trackers. Check the camera.

> For a physical robot, follow the on-site procedure to support it. If it has hands, check that the hand drivers are running.

### Know your controllers

X and Y are on the left controller. A and B are on the right. To click a stick, press it straight down.

| ![PICO controller button locations](../src/workbench/frontend/public/assets/guide/pico/controller-buttons.svg) | ![Grip and trigger positions on a controller](../src/workbench/frontend/public/assets/guide/pico/controller-hold.svg) |
| --- | --- |
| 1 Stick · 2 Menu · 3 Home · 4 Screenshot · 5 Grip · 6 Trigger | Use your index finger on the trigger and your middle finger on the side grip. |

## Capture workflow

### 1. Connect and calibrate PICO

1. Strap one tracker to each ankle. Keep the lights facing up and clear of clothing.
2. Open Motion Trackers in the headset. Check that both trackers are connected and enter your height.
3. **Keep your feet together throughout calibration. Do not stand with your feet apart.** Stand upright with the controllers at your sides and follow the headset prompts.

| ![How to wear the ankle trackers](../src/workbench/frontend/public/assets/guide/pico/tracker-wear.svg) | ![Height and left and right tracker connections](../src/workbench/frontend/public/assets/guide/pico/tracker-app.svg) |
| --- | --- |
| The image shows tracker placement. Bring your feet together before calibration. | Enter your height and check both connections. |

#### Connect XRoboToolkit

1. Open XRoboToolkit and enter the receiver’s LAN address in PC Service.
2. Under Tracking, check Controller. You can leave Head unchecked.
3. Under PICO Motion Tracker, set Mode to Full-body.
4. Under Data & Control, check Send. Look for WORKING in green next to Status at the top.

![XRoboToolkit connection and tracking settings with WORKING status](../src/workbench/frontend/public/assets/guide/pico/xrobotoolkit.svg)

Replace `<PC IP>` with the receiver’s LAN address.

### 2. Set up the task, start the workflow and calibrate the ground

Under **Current task**, select the task name or **Set up task** to open the recording settings.

- To start a new task, clear “**Resume existing session**”, choose the parent folder and enter a task name and instruction. Workbench appends the date to the name.
- To resume, check “**Resume existing session**” and select the original task folder. The target includes saved episodes. Increase it if you have already reached it.

Check the folder and **Target episodes**, then select **Save settings**. Under **Motion reference**, choose Retarget. G1 uses PICO by default. If the **Human input** selector appears, choose PICO. Check the **Control profile**.

> For LeRobot, select **Default recording** under **Data capture** → **Recording profile**. The **No cameras** profile omits the head camera images required by the default G1 conversion.

Select **Start workflow** in the bottom bar. If **Start capture workflow** opens, complete the settings and select **Confirm and start**. Recording starts separately.

If the motion reference is paused, click the right stick to resume. Stand upright with both feet flat on the floor. **Hold both grips, then press and release Y** to calibrate the ground. Check that the reference pose follows you in the preview.

### 3. Enter Tracking and switch reference modes

Check that **Controller** shows **Damping**. Press X + Y to enter **Stand**. Keep the physical robot supported. Wait at least two seconds and check that **Stand** is complete.

- With a separate velocity policy in the control profile, press Y + B to enter **Velocity**. Use the left stick to move and the right stick to turn. Press A + B to enter **Tracking**. Press Y + B again to return to **Velocity**.
- Without a separate velocity policy, press A + B to enter **Tracking** directly once **Stand** is complete.

Release all buttons after each combination and check the mode under **Controller**.

#### Choose the motion source

Choose a supported mode under **Motion reference** → **Reference mode**. On the controllers, release the left grip, hold the right grip, then press and release one letter button.

Reference preloads the selected planner at startup. If the model is missing or fails to load, Retarget can still run, but Planner and Hybrid are unavailable. Check the Reference startup log, fix the issue, and restart Reference.

| Shortcut | Action |
| --- | --- |
| `Right grip + X` | Retarget · Map the operator’s movements to the robot |
| `Right grip + Y` | Planner · Generate motion with the planner |
| `Right grip + B` | Hybrid · Teleoperate the upper body while the planner controls the lower body |
| `Right grip + A` | Inference · Use motion predicted by a model |

> Right grip + Y selects Planner as the motion source and leaves the controller mode unchanged. Y + B switches to the separate velocity policy when available.

During hand teleoperation, press a trigger to close that hand and release it to open.

### 4. Record, save or discard an episode

When **Data capture** shows **Ready**, select **Record** in the bottom bar. After the action, select **Stop & save**. Wait for saving to finish before recording the next episode.

On the controllers, hold the left grip and press and release A to start. Repeat to stop and save. Pausing the motion reference leaves recording active.

> To discard the current episode, select the trash icon or press Left grip + B. This takes effect immediately without confirmation.

To remove a saved episode, open **Episodes** and select ⋯ → **Delete** on its row. Check the episode and select **Confirm deletion**. The file moves to local trash. Existing datasets stay unchanged.

### 5. Finish recording

The recorder stops at the target count. To shut down the workflow, select **Stop workflow** in the bottom bar. Wait for the current episode to save and the modules started by Workbench to exit.

To stop only the recorder, open **Modules** and select **Stop** for **Recorder**. Closing the browser leaves the workflow running. View saved episodes in **Episodes**.

## Verify and convert

### 6. Check saved episodes and signals

Open **Episodes** in the bottom bar. Choose ⋯ → **Verify** on a row to check one episode, or **Verify all** to check the whole list.

“**Saved**” means the file is on disk. “**Verified**” means required signals have data and message counts, types and encodings match the recording metadata. Missing optional signals still allow the episode to pass.

Expand a row to see its path, message counts and missing signals. If required signals are missing, check the device and recording profile before recording again. After refreshing or changing folders, run verification again to see results.

### 7. Convert to a LeRobot dataset

1. Open **Episodes** → **Convert**. Select a finished recording or use **Browse** to open an older task folder. The recording must contain at least one saved episode.
2. All saved episodes are selected by default. For a subset, clear **Select all** and check individual episodes. Switching recordings selects all episodes again.
3. Choose a **Conversion profile**. The G1 default exports unpaused tracking at 30 Hz. Choose 15 Hz for a lower frame rate or All control states (including pauses) to retain valid frames from other states and pauses.
4. Leave Prompt blank to use the original instruction. Edits apply only to this conversion. For older recordings without an instruction, enter a dataset name (`task_YYYYMMDD`) and a prompt.
5. Check the full path under **Destination**. To save elsewhere, select **Change** and choose or create a parent folder. Select **Start conversion**.

> Conversion keeps the original recordings. Existing results are never overwritten. Choose a different destination if the dataset name is already in use.

### 8. Check progress, the dataset and the report

Select **Run in background** to close the progress window. Select “**Converting…**” in **Episodes** to reopen it while conversion is running.

Progress counts selected source episodes. When conversion finishes, check the exported episode and frame counts. Changes in control state, pauses or signal gaps can split one source episode into several training episodes.

The result window shows the dataset path. Expand **Show output paths** to find the folder containing `conversion_report.json`. After closing the window, go to **Modules** → **Convert** → **Status** to see the result.

If conversion fails, open **Modules** → **Convert** → **Logs**. If the default profile finds no usable frames, check for head camera images and unpaused tracking in the recording.

## VR shortcuts

Release the buttons to trigger a shortcut. For grip combinations, hold the indicated grips and release only the letter button. Keep the left grip released when switching reference modes.

### Controller

| Shortcut | Action |
| --- | --- |
| `X + Y` | Enter Stand from Damping. Without a separate velocity policy, return to Stand from Tracking. |
| `Y + B` | With a separate velocity policy, enter Velocity from Stand or Tracking. |
| `A + B` | Enter Tracking from Velocity, or directly from Stand if there is no separate velocity policy. |
| `A + B + X + Y` | Return to **Damping**. |

### Reference mode

| Shortcut | Action |
| --- | --- |
| `Right grip + X` | Retarget |
| `Right grip + Y` | Planner |
| `Right grip + B` | Hybrid |
| `Right grip + A` | Inference |

### Motion and calibration

| Shortcut | Action |
| --- | --- |
| `Press left stick` | Pause the motion reference. |
| `Press right stick` | Resume the motion reference. |
| `Both grips + X` | Reset human tracking and re-estimate height. |
| `Both grips + Y` | Recalibrate ground. |
| `Left and right triggers` | During teleoperation, press to close the corresponding hand and release to open it. |

### Recording controls

| Shortcut | Action |
| --- | --- |
| `Left grip + A` | Start recording. Repeat to stop and save. |
| `Left grip + B` | Discard the current episode. |
