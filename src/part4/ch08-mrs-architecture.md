# Chapter 8 — MRS Architecture Tour

## Goal

Stop treating the MRS stack as a black box. Understand each of the
four managers — estimation, control, uav, and constraint — and how
messages flow from sensors to actuators. Launch the stack, map every
log line to its producer, and watch the drone take off autonomously.

## What you will understand by the end

- The four managers and what each owns.
- The tracker/controller split.
- Where YAML configuration lives and in what order it loads.
- How `automatic_start` arms and takes off without manual services.

## Theory — the four managers

The MRS stack is a set of C++ nodes organized around four managers.
Each manager is a node that loads plugins (trackers, controllers,
estimators) and routes data between them.

### `estimation_manager`

Fuses sensor data into a single `nav_msgs/Odometry` on
`/uav1/estimation_manager/odom_main`. Supported estimators include:

- `gps_baro` — GPS for horizontal, barometer for vertical.
- `gps_garmin` — GPS for horizontal, Garmin rangefinder for vertical.
- `rtk` — RTK GPS. Centimeter precision.
- `vio` — visual-inertial odometry.

For the simulator, `gps_garmin` is the default. It publishes odometry
in the `uav1/gps_origin` frame, at the sim clock's rate (effectively
200 Hz).

### `control_manager`

The largest component. It owns two plugin groups:

- **Trackers** take a goal (a `Reference`, a trajectory, a
  `Vector3Stamped` velocity) and produce a smooth reference state at
  every control tick. The default tracker is `MpcTracker`.
- **Controllers** take the reference state and the current state from
  `estimation_manager` and produce thrust + attitude commands sent to
  the flight controller. The default is `MpcController` (in older
  releases, `Se3Controller`).

A tracker and a controller are always paired. Switching requires a
service call (`switch_tracker`, `switch_controller`).

### `uav_manager`

Owns the drone-level state machine: land, takeoff, emergency. It
delegates trajectory planning to `control_manager` and arms/disarms
via `hw_api`.

Key services:

- `/uav1/uav_manager/takeoff`
- `/uav1/uav_manager/land`
- `/uav1/uav_manager/land_home`
- `/uav1/uav_manager/midair_activation`

### `constraint_manager`

Holds the active constraint profile and switches between profiles on
request. A constraint profile is a dict of max velocities,
accelerations, jerks, and tilt angles. Profiles: `slow`, `medium`,
`fast`. Default on `gps_garmin`: `slow`.

### Data flow

```
     +----------------+
     | Gazebo sensors |
     +--------+-------+
              |
              v
 +------------+------------+
 |  estimation_manager     |----> /uav1/estimation_manager/odom_main
 +------------+------------+
              |
              v
 +------------+------------+
 |   control_manager       |
 |   (tracker + controller)|
 +------------+------------+
              |
              v
 +------------+------------+
 |   mrs_uav_px4_api       |----> PX4 (SITL)
 +-------------------------+
```

The `uav_manager` and `constraint_manager` sit on the side, issuing
commands into `control_manager`.

## What we are building

Nothing new in code — we understand what is already built. By the end
you launch the full stack, call `takeoff`, and match each log line to
its source.

## Do this — Step 1: Look at the stack launch file

```bash
$ cat $MRS_SIM/tmux/apriltag_landing/session.yml
```

Note the order of panes: `zenoh_router` first, then `gazebo`, then
`px4_api`, `core`, `status`, `autostart`, `takeoff`. Each waits for
a predecessor via `waitFor*` helpers:

- `waitForGazebo` — waits until `/clock` starts ticking.
- `waitForHwApi` — waits for PX4 API services.
- `waitForCore` — waits for the `control_manager` to announce ready.

These are MRS-provided bash helpers that poll for specific topics or
services.

## Do this — Step 2: Launch piece by piece

The quickest way to get the stack up is tmuxinator, which we cover in
Chapter 14. For understanding, launch pieces in separate terminals.

Terminal 1 — Zenoh router:

```bash
$ ros2 run rmw_zenoh_cpp rmw_zenohd
```

Expected: `[INFO] ... [ZENOH_ROUTER]: Starting router...`

Terminal 2 — set RMW and launch simulation:

```bash
$ export RMW_IMPLEMENTATION=rmw_zenoh_cpp
$ export GZ_SIM_RESOURCE_PATH=$MRS_SIM/models:$GZ_SIM_RESOURCE_PATH
$ ros2 launch mrs_uav_gazebo_simulator simulation.launch.py \
    world_file:=$MRS_SIM/tmux/apriltag_landing/world.sdf
```

Terminal 3 — wait for Gazebo, then spawn:

```bash
$ export RMW_IMPLEMENTATION=rmw_zenoh_cpp
$ ros2 service call /mrs_drone_spawner/spawn mrs_msgs/srv/String \
    "{value: '1 --x500 --enable-rangefinder --enable-bluefox-camera-down'}"
```

Terminal 4 — the PX4 API:

```bash
$ export RMW_IMPLEMENTATION=rmw_zenoh_cpp
$ ros2 launch mrs_uav_px4_api api.launch.py
```

Terminal 5 — the core (estimation, control, uav, constraint managers):

```bash
$ export RMW_IMPLEMENTATION=rmw_zenoh_cpp
$ ros2 launch mrs_uav_core core.launch.py \
    platform_config:=$(ros2 pkg prefix mrs_uav_gazebo_simulator)/share/mrs_uav_gazebo_simulator/config/mrs_uav_system/x500.yaml \
    world_config:=$MRS_SIM/tmux/apriltag_landing/config/world_config.yaml \
    custom_config:=$MRS_SIM/tmux/apriltag_landing/config/custom_config.yaml \
    network_config:=$MRS_SIM/tmux/apriltag_landing/config/network_config.yaml
```

Expected (abridged, ~150 lines):

```
[control_manager]: initializing
[estimation_manager]: Initialization of state estimators...
[estimation_manager]: Available estimators: [gps_baro, gps_garmin]
[control_manager]: loaded tracker 'MpcTracker'
[control_manager]: loaded tracker 'LandoffTracker'
[control_manager]: loaded controller 'MpcController'
[control_manager]: loaded controller 'Se3Controller'
[constraint_manager]: active constraint 'slow'
[uav_manager]: ready
[control_manager]: ready
```

That sequence of "loaded X" lines is a map of the stack's plugins.
For every plugin name you see, there is a YAML file somewhere under
`$MRS_SIM/config/` or the MRS source tree that configures it.

## Do this — Step 3: Map log lines to nodes

```bash
$ ros2 node list
```

You will see many nodes:

```
/uav1/estimation_manager
/uav1/control_manager
/uav1/uav_manager
/uav1/constraint_manager
/uav1/hw_api
/uav1/automatic_start
...
```

For each, read its log. Every `[xxx_manager]:` line is that node
talking. When a future chapter says "the control_manager logs
`ascending`", you know which terminal to look at.

## Do this — Step 4: Look at the config files

Four YAML files configure the core:

- **platform config** — `config/mrs_uav_system/x500.yaml` — platform
  (drone) specific values: mass, propeller count, motor constants.
- **world config** — `config/world_config.yaml` — world-specific:
  safety area, world origin in lat/lon.
- **custom config** — project-specific overrides. You saw this in
  `tmux/apriltag_landing/config/custom_config.yaml` — it sets the
  active controller to `MpcController`.
- **network config** — list of UAVs on this network (for multi-UAV).

Open the custom config:

```bash
$ cat $MRS_SIM/tmux/apriltag_landing/config/custom_config.yaml
```

Note these keys:

```yaml
mrs_uav_managers:
  estimation_manager:
    state_estimators: ["gps_garmin"]
    initial_state_estimator: "gps_garmin"

  control_manager:
    safety:
      min_throttle_null_tracker: 0.1

  uav_manager:
    takeoff:
      after_takeoff:
        controller: "MpcController"
        tracker:    "MpcTracker"
```

Every key overrides a default defined deeper in the MRS source. The
file is sparse — only the keys you want to change.

Loading order: defaults in MRS source → platform → world → network
→ custom. Later entries override earlier. To figure out the final
active value of any parameter, look at the `custom`, `network`,
`world`, and `platform` files in that order.

## Do this — Step 5: Automatic start

Terminal 6:

```bash
$ ros2 launch mrs_uav_autostart automatic_start.launch.py \
    custom_config:=$MRS_SIM/tmux/apriltag_landing/config/automatic_start.yaml
```

`automatic_start` is a state machine node that:

1. Waits for `mavros_offboard_mode` to become available.
2. Arms the drone.
3. Switches to offboard mode.
4. Calls `takeoff`.

Expected log:

```
[automatic_start]: waiting for offboard
[automatic_start]: arming
[automatic_start]: switching to offboard
[automatic_start]: takeoff
[uav_manager]: takeoff has been called
[control_manager]: switching to tracker 'LandoffTracker'
[control_manager]: ascending
[uav_manager]: takeoff finished successfully
[control_manager]: switching to tracker 'MpcTracker'
```

Drone takes off to 1.5 m autonomously, then hovers.

## Do this — Step 6: Call a couple of services manually

```bash
$ ros2 topic echo /uav1/estimation_manager/odom_main --once | head -30
```

Expected: a `nav_msgs/Odometry` message with `position.z ≈ 1.5` and
small x/y.

```bash
$ ros2 service call /uav1/control_manager/goto mrs_msgs/srv/ReferenceSrv \
    "{reference: {position: {x: 2, y: 1, z: 2}, heading: 0}}"
```

The drone should fly to `(2, 1, 2)`. If the call hangs — that is
Chapter 10's problem — see the note below.

> **Note** — Depending on your Zenoh version, `ros2 service call` may
> hang on "waiting for service". If so, publish on the `reference`
> topic instead (Chapter 9 shows how) or skip to Chapter 10 to learn
> the general fix.

## Do this — Step 7: Land

```bash
$ ros2 service call /uav1/uav_manager/land std_srvs/srv/Trigger
```

Expected:

```
[uav_manager]: land has been called
[control_manager]: switching to tracker 'LandoffTracker'
[control_manager]: descending
[uav_manager]: land finished successfully
[uav_manager]: disarming
```

## What can go wrong

### `core.launch.py` hangs after `waiting for PX4`

PX4 SITL inside the x500 model did not start, or the `hw_api` is not
up. Check Terminal 4's logs. Often: the spawner was called before
Gazebo had fully loaded the physics engine.

### Takeoff fails with `not enough thrust`

The mass in the platform config does not match the model mass.
Edit `x500.yaml` or the custom config's `mass_correction`.

### Drone oscillates violently during hover

Controller and tracker mismatch, or the active controller is
`Se3Controller` on `gps_garmin` (it does not damp oscillations well
with noisy odom). The custom config in MRS's apriltag_landing forces
`MpcController` for this reason.

### `control_manager` repeatedly logs "tracker output not received"

The tracker is active but not producing a reference — usually a sign
that you have not called `takeoff` yet, or a service call was
rejected and the control_manager is in the "NullTracker" state.

## Checkpoint

You can launch the full MRS stack piece by piece, see the drone take
off, call `goto`, and land — all while knowing which node is
producing each log line and which YAML file overrides which value.

Chapter 9 digs into `control_manager` — the tracker/controller split,
what `goto` does under the hood, and when to publish a continuous
reference vs. call `goto` once.
