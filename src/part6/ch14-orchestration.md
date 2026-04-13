# Chapter 14 — Orchestration and Debugging

## Goal

Wrap the entire project in a tmuxinator session so that a single
command brings up Gazebo, the MRS stack, the AprilTag detector, and
the landing node — in the correct order. Then build out the debugging
habits that will save you hours on your own projects.

## What you will understand by the end

- Why `tmuxinator` (via `mrs_modules_msgs`'s `start.sh` pattern) is
  the de-facto launcher for MRS setups.
- The pane order required by the MRS stack and what each pane depends
  on.
- A catalogued set of failure modes — the exact ones that appear
  when you build this project from scratch — with a diagnostic
  recipe each.
- Which log to look at first for any given symptom.

## Theory — why not one big launch file?

ROS 2 launch files are excellent for launching *nodes*. They are
awkward for launching *services* with wait conditions, tailing logs
in human-readable panes, and surviving one node's crash without
nuking the rest. A tmux session addresses all three:

- Each long-running piece runs in its own pane with its own scrollback.
- Startup order is enforced by `waitFor*` shell helpers.
- You can Ctrl-C one pane and relaunch it without tearing down the rest.

MRS ships a tmuxinator wrapper (`start.sh` + `session.yml`) used
across every tmux-based demo in `mrs_uav_gazebo_simulator/tmux/`.
Our project follows the same template.

### Pane order and dependencies

```
 1. zenoh_router      — must start first. Discovery.
 2. gazebo            — must wait for the router, simulator world.
 3. spawn_drone       — waits for Gazebo, calls mrs_drone_spawner.
 4. hw_api            — depends on spawn.
 5. core              — estimation/control/uav/constraint managers.
 6. status            — mrs_uav_status for visibility (optional).
 7. automatic_start   — arms + offboards + takeoff.
 8. apriltag          — depends on camera topics being live.
 9. landing_node      — depends on everything above.
10. rviz             — optional visualizer.
```

Violating this order yields specific failures:

- Start MRS core before Gazebo → "waiting for `/clock`" forever.
- Start `hw_api` before the drone is spawned → "no PX4 detected".
- Start landing node before `apriltag_node` → "no tag yet" forever.

## Do this — Step 1: The session file

Look at the existing apriltag tmux setup:

```bash
$ cat $MRS_SIM/tmux/apriltag_landing/session.yml
```

You will see something very close to this (abridged):

```yaml
name: apriltag_landing
root: ./

pre_window: |
  export UAV_NAME=uav1
  export RMW_IMPLEMENTATION=rmw_zenoh_cpp
  export GZ_SIM_RESOURCE_PATH=$MRS_SIM/models:$GZ_SIM_RESOURCE_PATH

windows:
  - zenoh_router:
      layout: tiled
      panes:
        - ros2 run rmw_zenoh_cpp rmw_zenohd

  - simulation:
      layout: tiled
      panes:
        - waitForRos; ros2 launch mrs_uav_gazebo_simulator simulation.launch.py world_file:=$MRS_SIM/tmux/apriltag_landing/world.sdf

  - spawn:
      layout: tiled
      panes:
        - waitForGazebo; ros2 service call /mrs_drone_spawner/spawn mrs_msgs/srv/String "{value: '1 --x500 --enable-rangefinder --enable-bluefox-camera-down'}"

  - hw_api:
      layout: tiled
      panes:
        - waitForHwApi; ros2 launch mrs_uav_px4_api api.launch.py

  - core:
      layout: tiled
      panes:
        - waitForHwApi; ros2 launch mrs_uav_core core.launch.py platform_config:=$(ros2 pkg prefix mrs_uav_gazebo_simulator)/share/mrs_uav_gazebo_simulator/config/mrs_uav_system/x500.yaml world_config:=./config/world_config.yaml custom_config:=./config/custom_config.yaml network_config:=./config/network_config.yaml

  - status:
      layout: tiled
      panes:
        - waitForCore; ros2 run mrs_uav_status status

  - autostart:
      layout: tiled
      panes:
        - waitForCore; ros2 launch mrs_uav_autostart automatic_start.launch.py custom_config:=./config/automatic_start.yaml

  - apriltag:
      layout: tiled
      panes:
        - waitForTopic /uav1/bluefox_down/image_raw; ros2 run apriltag_ros apriltag_node --ros-args --params-file $(ros2 pkg prefix apriltag_landing)/share/apriltag_landing/config/apriltag_params.yaml -r image_rect:=/uav1/bluefox_down/image_raw -r camera_info:=/uav1/bluefox_down/camera_info

  - landing:
      layout: tiled
      panes:
        - waitForTopic /uav1/estimation_manager/odom_main; sleep 5; ros2 run apriltag_landing landing_node
```

Five helpers worth knowing (provided by MRS's `bash_profile.sh`):

- `waitForRos` — waits for a ROS 2 node to be reachable.
- `waitForGazebo` — waits until `/clock` ticks.
- `waitForHwApi` — waits for `/uav1/hw_api` services.
- `waitForCore` — waits until `control_manager` reports ready.
- `waitForTopic <topic>` — waits for the first message on a topic.

Each pane blocks on its prerequisite before running its real command.

## Do this — Step 2: The `start.sh` wrapper

```bash
$ cat $MRS_SIM/tmux/apriltag_landing/start.sh
```

Typical contents:

```bash
#!/bin/bash
SESSION_NAME=apriltag_landing
# start the session
tmuxinator start -p ./session.yml
```

Run it:

```bash
$ cd $MRS_SIM/tmux/apriltag_landing
$ ./start.sh
```

A new tmux session opens. Panes populate in order. Within ~30 s you
should see the drone take off in Gazebo; within ~35 s the landing
node starts reporting SEARCHING; as soon as the drone's trajectory
crosses over the tag (automatic_start takes off to a position that
lets you see the tag directly — in our world, that is over the tag),
it transitions APPROACHING → LANDING and touches down.

Detach the tmux session with `Ctrl-b d`. Reattach with:

```bash
$ tmux a -t apriltag_landing
```

Kill everything:

```bash
$ tmux kill-session -t apriltag_landing
```

## Do this — Step 3: Pane-by-pane inspection

When something misbehaves, cycle through panes with `Ctrl-b n` and
read logs in order. The canonical checklist:

1. `zenoh_router` — is it alive and not spamming errors?
2. `simulation` — Gazebo window open? `ros_gz_bridge: Ready` printed?
3. `spawn` — did the call return `success=True`?
4. `hw_api` — `ready` line?
5. `core` — all managers `ready`?
6. `autostart` — `takeoff finished successfully`?
7. `apriltag` — detections flowing?
8. `landing` — SEARCHING → APPROACHING → LANDING?

The first pane that is *not* happy is the one to fix.

## Failure catalog

Each of these appeared during this book's development. Diagnose
quickly.

### "waiting for service to become available" forever

**Symptom.** `ros2 service call /uav1/uav_manager/takeoff ...` never
returns; service is visible in `ros2 service list`.

**Diagnosis.** Zenoh services problem (Chapter 10). Confirm
`RMW_IMPLEMENTATION=rmw_zenoh_cpp` and that `rmw_zenohd` is running.

**Fix.** Either retry the call (often works the second time), or use
the topic-based path (`fly_reference`, or `landing_node` with direct
`reference` topic publishing). For genuinely one-shot commands
(takeoff, land), accept that the first call may hang and Ctrl-C-retry.

**Avoid.** Default to topics for continuous control; reserve services
for one-shot actions only.

### Drone takes off but does not move after `goto`

**Symptom.** `ros2 service call /uav1/control_manager/goto ...`
appears to succeed, but the drone stays put.

**Diagnosis.** `async_send_request`'s response never arrives (Zenoh),
but the *request* did reach the server. The drone started moving,
hit a constraint, and idled. Or: you issued many goto calls in
succession, each resetting the trajectory.

**Fix.** Echo `ros2 topic echo /uav1/control_manager/diagnostics
--once` — look at `active_tracker` and `tracker_status`. If
`active_tracker` is `MpcTracker` and `goal` is set, the drone is
mid-flight and has simply not reached it yet. Wait.

**Avoid.** Use the `reference` topic (Chapter 9's `fly_reference`) for
commands that happen more than once.

### Tag TF never appears in `rqt_tf_tree`

**Symptom.** `/detections` is publishing, but there is no
`apriltag_36h11_id0` frame.

**Diagnosis.** `pose_estimation_method` is not `"pnp"`, or `tag.ids /
frames / sizes` triplet is empty or mismatched.

**Fix.** Re-read `config/apriltag_params.yaml` (Chapter 12). All three
arrays must be the same length.

**Avoid.** Keep the three arrays visually aligned in the YAML — it is
a common Python- or YAML-style alignment error.

### AprilTag detected but `z` in odom frame is wrong

**Symptom.** `tf2_echo uav1/gps_origin apriltag_36h11_id0` returns a
`z` of 0.6 when the tag is at ground level.

**Diagnosis.** The `size` parameter in `apriltag_params.yaml` does not
match the physical tag size. `apriltag_ros` scales the translation by
the tag size — wrong size → wrong translation, linearly.

**Fix.** Measure the tag (or read the SDF), set `size` and
`tag.sizes` accordingly. For our world: 0.6 m.

**Avoid.** Treat `size` as a critical parameter, not a cosmetic one.

### Drone drifts off the tag during descent

**Symptom.** Land is called, drone descends, touches down ~30 cm off
the tag.

**Diagnosis.** The `bluefox_down → fcu` static transform in the SDF
is slightly off from where the camera model says the camera is. Or,
for a tilted drone mid-descent, the unprojection shortcut assumes
`Z = altitude`, which is not quite true when the drone is nose-down
during deceleration.

**Fix.** Either (a) fine-tune the sensor `<pose>` in the drone SDF by
reading the projected-back-to-image pixel from `unproject_pixel`
(Chapter 11) and adjusting until it matches the tag centroid; or (b)
latch the target when the drone is still level (our landing node
already does this).

**Avoid.** Latch early; descend vertically.

### `colcon build` finishes with "0 packages selected"

**Symptom.**

```
Summary: 0 packages finished [0.07s]
```

**Diagnosis.** You are in the wrong directory. `colcon` searches the
current working directory for packages. Workspace root is expected,
not the source directory of a single package.

**Fix.**

```bash
$ cd ~/ros2_book_ws
$ colcon build --packages-select apriltag_landing
```

**Avoid.** A shell alias that `cd`s to the workspace before every
build.

### TF extrapolation exceptions when Gazebo is paused

**Symptom.**

```
[ERROR] lookupTransform: Lookup would require extrapolation into the future.
```

**Diagnosis.** Gazebo pauses publishing `/clock`. Nodes using
`use_sim_time: true` see time stop advancing. TF buffers age; any
lookup asking for "now" extrapolates beyond the latest data.

**Fix.** Unpause Gazebo (space bar in the Gazebo GUI). Or, if
stepping through physics frame-by-frame, query TF with an explicit
timestamp at the last known sim time.

**Avoid.** Prefer `tf2::TimePointZero` ("latest available") over `now()`
in nodes that must tolerate paused sims.

### Drone explodes in mid-air visually (mesh glitch)

**Symptom.** Gazebo renders garbled triangles or the drone
"disappears" under Ogre2.

**Diagnosis.** Missing mesh or texture in `GZ_SIM_RESOURCE_PATH`.

**Fix.** Re-export `GZ_SIM_RESOURCE_PATH` including
`$MRS_SIM/models` and the path to your AprilTag world. Relaunch
Gazebo.

**Avoid.** Put the export in `~/.bashrc` or in the tmux session's
`pre_window` (ours does — see Step 1).

### `apriltag_node` CPU pegged, detections dropping

**Symptom.** `ros2 topic hz /detections` reports far below camera
rate, detector pane shows 100% CPU.

**Diagnosis.** `threads: 1` on a multi-core machine, or `decimate:
1.0` with a high-resolution image. For our 752×480 image neither
should apply; check your YAML.

**Fix.** Raise `threads`, raise `decimate` (at the cost of minimum
tag size).

### Drone lands, disarms, then the whole stack crashes

**Symptom.** Post-landing, `control_manager` errors out with "tracker
reports disarm".

**Diagnosis.** Expected. `LandoffTracker` disarms as its final step;
`control_manager` then has no active tracker. Not a bug.

**Fix.** Ignore. Kill the stack to re-run the demo.

## Diagnostic toolbox — your starter kit

Keep these commands at your fingertips:

```bash
# What nodes are alive?
ros2 node list

# What is this node publishing/subscribing/offering?
ros2 node info /uav1/control_manager

# What topics exist?
ros2 topic list

# At what rate is a topic publishing?
ros2 topic hz /uav1/bluefox_down/image_raw

# What is in this message? (one message then exit)
ros2 topic echo /uav1/control_manager/diagnostics --once

# Is this service live?
ros2 service list | grep land

# What is TF showing right now?
ros2 run tf2_ros tf2_echo <parent> <child>

# Generate a PDF of the whole TF tree
ros2 run tf2_tools view_frames

# Inspect Zenoh router state
curl -s localhost:8000/@/router/local | jq
```

Reach for `topic hz` first (is anything flowing?), `node info` second
(am I connected to what I think I am?), and `tf2_echo` third (is the
geometry what I think it is?). Ninety percent of mystery failures
resolve in that triage order.

## Checkpoint — the whole system

You now have:

- A tmux session that starts the simulator, drone, MRS stack,
  detector, and landing node in the right order.
- A catalog of failures and their diagnostic recipes.
- A muscle-memory toolbox for ROS 2 debugging.

Running `./start.sh` ends with the drone landing on the tag, every
time.

## Where to go next

The appendices expand three threads:

- **Appendix A — Debugging toolbox.** Deeper dives into `ros2 bag`,
  `rqt_graph`, `rqt_plot`, GDB on ROS 2 nodes.
- **Appendix B — Extending the demo.** Adding more tags, making the
  tag move, two-drone coordination.
- **Appendix C — Reading MRS source code.** How to find the right
  file when a parameter's behavior surprises you.

Beyond this book, the MRS wiki and the source of the stack itself are
the best references. The stack is large but the four-managers
architecture you learned in Chapter 8 holds throughout — every piece
slots into one of the four.
