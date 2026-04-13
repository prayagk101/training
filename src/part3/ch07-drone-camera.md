# Chapter 7 — A Drone with a Downward Camera

## Goal

Spawn the MRS x500 quadrotor with a downward Bluefox camera. See the
AprilTag in the camera feed. Understand how the camera's intrinsics
flow from the SDF into `/uav1/bluefox_down/camera_info`.

## What you will understand by the end

- `mrs_drone_spawner` and its `--enable-*` flags.
- The SDF `<sensor type="camera">` block, field by field.
- How `<horizontal_fov>` and image dimensions determine the K matrix.
- The camera frame chain: `uav1/fcu → uav1/bluefox_down →
  uav1/bluefox_down/optical`.

## Theory

### The drone spawner

`mrs_drone_spawner` is an MRS-provided service node. You start it once
at simulation launch. Each call to its `/mrs_drone_spawner/spawn`
service:

1. Generates an SDF description based on flags you passed.
2. Spawns the model in Gazebo at a chosen pose.
3. Wires the camera, LiDAR, IMU, and other sensors into the ROS-Gazebo
   bridge.
4. Publishes the drone's TF chain.

The flags it accepts are `--enable-rangefinder`, `--enable-bluefox-camera-down`,
`--enable-ouster`, and so on. Each flag adds a sensor.

### Camera intrinsics from SDF

A pinhole camera model has four intrinsic parameters: `fx`, `fy`, `cx`,
`cy`. Gazebo derives these from the SDF:

- `fx = (width / 2) / tan(horizontal_fov / 2)`
- `fy = fx` (square pixels; Gazebo assumes aspect ratio from image
  dimensions).
- `cx = width / 2`
- `cy = height / 2`

For the Bluefox: `horizontal_fov = 2.1 rad`, `width = 752`,
`height = 480`:

- `fx = 376 / tan(1.05) ≈ 216.4`
- `cx = 376`
- `cy = 240`

Gazebo publishes these in the `CameraInfo` message's `k` field:

```
k = [fx,  0, cx,
      0, fy, cy,
      0,  0,  1]
```

When the real landing node reads `camera_info` in Chapter 11, it gets
these numbers directly.

### The camera frame chain

Three frames related to the camera:

- **`uav1/fcu`** — the flight controller's body frame. x forward, y
  left, z up.
- **`uav1/bluefox_down`** — the camera's mounting frame. Translated
  downward from `fcu`, rotated so its z-axis points down.
- **`uav1/bluefox_down/optical`** — the image-plane frame. Rotated
  from `bluefox_down` by `(roll=-π/2, pitch=0, yaw=-π/2)` to match
  the optical convention (Chapter 4).

`CameraInfo.header.frame_id` is set to the optical frame. Every
image you get is referenced to optical. TF chains handle the
transformation back to `fcu` or to `world`.

## What we are building

Extend the simulation so that:

1. The MRS stack comes up (but we'll treat it as a black box —
   details in Chapter 8).
2. An x500 quadrotor with a downward Bluefox camera is spawned.
3. You see the AprilTag in `rqt_image_view` via the bridged topic.

## Do this — Step 1: Clone the MRS simulator (if you haven't)

```bash
$ cd ~/git
$ git clone https://github.com/ctu-mrs/mrs_uav_gazebo_simulator.git
$ cd mrs_uav_gazebo_simulator
```

Look at the provided launch file:

```bash
$ ls launch/
simulation.launch.py
mrs_drone_spawner.launch.py
```

You already read `simulation.launch.py` back in your exploration —
it starts Gazebo, the bridge, and `mrs_drone_spawner`.

## Do this — Step 2: Run the simulation launch

Gazebo and the bridge come up together. Run them against our
AprilTag world:

```bash
$ export GZ_SIM_RESOURCE_PATH=~/git/mrs_uav_gazebo_simulator/models:$GZ_SIM_RESOURCE_PATH
$ ros2 launch mrs_uav_gazebo_simulator simulation.launch.py \
    world_file:=~/ros2_book_ws/src/apriltag_landing/worlds/apriltag.sdf
```

Expected (abridged):

```
[gazebo]: ...
[ros_gz_bridge]: Ready to run with topic bridges:
[mrs_drone_spawner]: Spawner ready — call /mrs_drone_spawner/spawn
```

The Gazebo window shows your green world with the AprilTag, no drone
yet.

## Do this — Step 3: Spawn the drone

In another terminal:

```bash
$ ros2 service call /mrs_drone_spawner/spawn mrs_msgs/srv/String \
    "{value: '1 --x500 --enable-rangefinder --enable-bluefox-camera-down'}"
```

Expected response:

```
response:
mrs_msgs.srv.String_Response(success=True, message='...')
```

In the Gazebo window, a quadrotor appears on the ground near the
world origin.

The `String` service is an MRS convention: one string argument
packed with everything. The prefix `1` is the UAV ID (this becomes
`uav1`). Then `--x500` is the model, and the `--enable-*` flags add
sensors.

## Do this — Step 4: Verify the topics

```bash
$ ros2 topic list | grep bluefox
```

Expected:

```
/uav1/bluefox_down/camera_info
/uav1/bluefox_down/image_raw
```

```bash
$ ros2 topic hz /uav1/bluefox_down/image_raw
```

Expected:

```
average rate: 30.000
```

```bash
$ ros2 topic echo /uav1/bluefox_down/camera_info --once
```

Expected (abridged):

```
header:
  frame_id: uav1/bluefox_down/optical
  stamp: {sec: 12, nanosec: 345000000}
height: 480
width: 752
k:
- 216.4107
- 0.0
- 376.0
- 0.0
- 216.4107
- 240.0
- 0.0
- 0.0
- 1.0
distortion_model: plumb_bob
d: [0.0, 0.0, 0.0, 0.0, 0.0]
```

Match this against the theory calculation above. `fx = 216.41`,
`cx = 376`, `cy = 240`. Intrinsics propagated from the SDF correctly.

## Do this — Step 5: See the tag

```bash
$ rqt_image_view /uav1/bluefox_down/image_raw
```

The drone is at `(0, 0, 0)` on the ground and not airborne yet, so
the camera sees grass. Take off to see the tag.

In yet another terminal, use MRS's `uav_manager` to arm and take off.
In Chapter 8 we automate this; for now, the quickest path is the
MRS "automatic start" mechanism used by the tmux sessions:

```bash
$ ros2 service call /uav1/hw_api/arming std_srvs/srv/SetBool "{data: true}"
$ ros2 service call /uav1/hw_api/offboard std_srvs/srv/Trigger
$ ros2 service call /uav1/uav_manager/takeoff std_srvs/srv/Trigger
```

You might see some of these hang — Zenoh services. Use the workaround
from Chapter 1 (unset `RMW_IMPLEMENTATION`) or skip ahead and read
Chapter 10 now. Either way, the drone should take off to about 1.5 m.

Once airborne, the Bluefox feed in `rqt_image_view` shows the tag
centered in the view when the drone is over it.

## Do this — Step 6: Inspect the TF chain

```bash
$ ros2 run tf2_tools view_frames
```

Open the PDF. You'll see something like:

```
world
 └── uav1/world
      └── uav1/gps_origin
           └── uav1/fcu
                ├── uav1/garmin_down
                └── uav1/bluefox_down
                     └── uav1/bluefox_down/optical
```

Trace the chain: `world → uav1/world` is static (world alignment).
`uav1/gps_origin → uav1/fcu` is the dynamic drone motion (published by
the estimation_manager). `uav1/fcu → uav1/bluefox_down → optical`
is the static camera mount.

## Do this — Step 7: Understand the SDF camera block

The `mrs_drone_spawner` inserted a block like this into the drone's
SDF:

```xml
<sensor name="bluefox_down" type="camera">
  <topic>/uav1/bluefox_down/image_raw</topic>
  <gz_frame_id>uav1/bluefox_down/optical</gz_frame_id>
  <pose>0 0 -0.05 0 1.5707963 0</pose>
  <update_rate>30</update_rate>
  <camera>
    <horizontal_fov>2.1</horizontal_fov>
    <image>
      <width>752</width>
      <height>480</height>
      <format>R8G8B8</format>
    </image>
    <clip><near>0.01</near><far>100</far></clip>
  </camera>
  <always_on>1</always_on>
</sensor>
```

Every field matters:

- **`<pose>0 0 -0.05 0 1.57 0</pose>`** — 5 cm below FCU, pitched 90°
  (camera pointing down).
- **`<topic>`** — the Gazebo-side topic name. The bridge converts it
  to ROS.
- **`<gz_frame_id>`** — what `CameraInfo.header.frame_id` will be.
- **`<horizontal_fov>`** — determines `fx`.
- **`<image>`** — resolution.
- **`<update_rate>`** — rate at which the sensor plugin fires. Images
  at 30 Hz, IMU at 200 Hz, etc.

In your own projects you rarely write these blocks by hand — the
spawner templates them — but reading one in a third-party drone's SDF
is a skill you need.

## What can go wrong

### Drone spawns but camera topics do not appear

You did not pass `--enable-bluefox-camera-down` to the spawner.
Despawn and respawn with the flag:

```bash
$ ros2 service call /world/apriltag_world/remove ros_gz_interfaces/srv/DeleteEntity \
    "{entity: {name: 'uav1'}}"
$ ros2 service call /mrs_drone_spawner/spawn mrs_msgs/srv/String \
    "{value: '1 --x500 --enable-rangefinder --enable-bluefox-camera-down'}"
```

### Image rate drops when the drone moves fast

Gazebo's sensor plugin shares a thread with physics. Lower the
physics rate in the world SDF or lower the camera's `<update_rate>`.
For the landing demo, 30 Hz is plenty.

### CameraInfo's frame_id differs from the TF frame

Check the SDF — `<gz_frame_id>` must match what the TF broadcaster
publishes. A mismatch makes every TF lookup from the image fail with
`LookupException`.

### Tag appears as a flat square (no pattern)

GUI render engine is OGRE1. See Chapter 5's pitfall: edit
`gui.config` so `MinimalScene` uses `<engine>ogre2</engine>`.

### Drone takes off but overshoots wildly and crashes

The default constraint profile is `slow` but the default takeoff
height might be `5 m` — the drone tilts aggressively to reach it. Use
the default MRS takeoff height (1.5 m) or read ahead to Chapter 8 to
tune this properly.

## Checkpoint

Simulation state:

- Gazebo world with AprilTag at `(3, 0)`.
- x500 quadrotor with downward Bluefox camera spawned as `uav1`.
- `/uav1/bluefox_down/image_raw` at 30 Hz, intrinsics published on
  `/uav1/bluefox_down/camera_info`.
- TF chain from `world` to `uav1/bluefox_down/optical`.

In Chapter 8 we stop treating the MRS stack as a black box and dive
into its architecture. By the end of it you will understand every log
line that scrolled by when you ran `simulation.launch.py`.
