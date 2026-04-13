# Chapter 6 — The ros_gz Bridge

## Goal

Gazebo and ROS 2 use different serialization formats. `ros_gz_bridge`
is the shim that converts between them. By the end of this chapter
your ROS 2 nodes subscribe to Gazebo's `/clock` and an in-simulation
camera image.

## What you will understand by the end

- Why Gazebo and ROS 2 need a bridge at all.
- The bridge manifest syntax and the `[`/`@`/`]` direction operators.
- The difference between one-way and bidirectional bridges.
- How `use_sim_time` synchronizes ROS 2 with simulation time.
- How the MRS launch files configure the bridge automatically.

## Theory

### Why a bridge?

Gazebo has its own publish-subscribe system (`gz topic`), its own
message library (`gz::msgs`), and its own service layer (`gz service`).
None of these talk to ROS 2 directly. When you want Gazebo's simulated
camera to appear in ROS 2 as a `sensor_msgs/Image`, you need a process
that:

1. Subscribes to the Gazebo topic with a `gz::msgs::Image`.
2. Converts the message to `sensor_msgs::msg::Image`.
3. Publishes on the ROS 2 side.

That process is `parameter_bridge` from the `ros_gz_bridge` package.
It runs as a node, takes a list of bridge specifications, and keeps
the two sides in sync.

### The direction operators

Every bridge specification has this shape:

```
<ros_topic>@<ros_type>[GZ_OPERATOR]<gz_type>
```

The middle character between ROS type and Gazebo type is a direction
operator:

- **`[`** — Gazebo → ROS. Gazebo publishes, ROS subscribes. Use for
  sensors (clock, images, odometry).
- **`]`** — ROS → Gazebo. ROS publishes, Gazebo subscribes. Use for
  commands (twist to a mobile base plugin).
- **`@`** — bidirectional. Rare.

The whole string is one argument to the bridge. A bridge with multiple
specs takes multiple such arguments.

### Sim time vs wall time

Gazebo publishes its clock on `/world/<name>/clock` in Gazebo topic
space. Bridged to `/clock` in ROS 2. Any ROS 2 node started with
`use_sim_time: true` uses `/clock` as its time source instead of
system time.

Why does this matter? When Gazebo is paused, `/clock` stops advancing.
A node on sim time also freezes — its timers stop firing, its
`now()` returns the frozen stamp, its TF lookups for "now" become
stable. This is what you want: the sim is paused, your controller
should not integrate.

A node on wall time, in contrast, keeps running through a pause, its
stamps drift away from the sim clock, and every `lookupTransform`
call throws `ExtrapolationException into the future`.

**Rule**: if your node interacts with Gazebo at all — sensors,
actuators, TF — set `use_sim_time: true`.

## What we are building

- A bridge manifest that forwards `/clock`, `/world/.../create`, and a
  camera image.
- A ROS 2 subscriber that prints sim time and the image stamp.
- Demonstration of what happens under pause.

## Do this — Step 1: Install the bridge

The bridge ships with ROS 2 Jazzy's `ros-gz` metapackages:

```bash
$ dpkg -l ros-jazzy-ros-gz-bridge | tail -1
```

Expected (version may differ):

```
ii  ros-jazzy-ros-gz-bridge  1.0.x-1noble  amd64  ...
```

If missing: `sudo apt install ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-sim`.

## Do this — Step 2: Write a minimal bridge launch file

Create `launch/bridge.launch.py`:

```python
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/world/apriltag_world/create"
            "@ros_gz_interfaces/srv/SpawnEntity",
        ],
        remappings=[
            ("/world/apriltag_world/create", "~/spawn_entity"),
        ],
        output="screen",
    )
    return LaunchDescription([bridge])
```

- `/clock@...[gz.msgs.Clock` bridges Gazebo's clock into ROS 2.
  Gazebo → ROS (`[`).
- `/world/apriltag_world/create@...SpawnEntity` bridges the spawn
  service. Services use `@` because they are request + response, not
  one-way.
- The `remappings` entry renames the bridged service to something
  shorter that client code actually uses.

## Do this — Step 3: Start Gazebo and the bridge

Terminal 1:

```bash
$ export GZ_SIM_RESOURCE_PATH=~/ros2_book_ws/src/apriltag_landing/models:$GZ_SIM_RESOURCE_PATH
$ gz sim -r ~/ros2_book_ws/src/apriltag_landing/worlds/apriltag.sdf
```

Terminal 2 (after Gazebo is fully loaded):

```bash
$ ros2 launch apriltag_landing bridge.launch.py
```

Expected:

```
[INFO] [ros_gz_bridge]: Ready to run with topic bridges:
[INFO] [ros_gz_bridge]:   /clock          (rosgraph_msgs/msg/Clock) @ (gz.msgs.Clock)  [direction: GZ_TO_ROS]
[INFO] [ros_gz_bridge]:   /world/apriltag_world/create (ros_gz_interfaces/srv/SpawnEntity) ...
```

## Do this — Step 4: Confirm /clock flows

Terminal 3:

```bash
$ ros2 topic hz /clock
```

Expected:

```
average rate: 1000.000
  min: 0.000s max: 0.002s std dev: 0.00005s window: 50
```

1000 Hz — Gazebo's physics step rate. If you see nothing, Gazebo is
paused (click the play button) or the bridge did not actually start.

```bash
$ ros2 topic echo /clock --once
```

Expected:

```
clock:
  sec: 123
  nanosec: 456000000
```

A sim time — small integers that grow from zero, not a real Unix
timestamp. That confirms `/clock` is sim time, not wall time.

## Do this — Step 5: Run your status_publisher on sim time

Kill whatever `bringup.launch.py` is running from earlier chapters,
then:

```bash
$ ros2 run apriltag_landing status_publisher \
    --ros-args -p use_sim_time:=true
```

In terminal 3:

```bash
$ ros2 topic echo /uav1/status --once
```

Now pause Gazebo (click the pause button in the GUI).
`ros2 topic hz /uav1/status` should stop reporting new messages —
the timer is on sim time and sim time is frozen. Click play and
publishing resumes.

> **Note** — From Chapter 8 onward every node you launch will have
> `use_sim_time: true`. Either pass it on the CLI, set it in YAML,
> or add it to the launch file's `parameters=[...]` list.

## Do this — Step 6: Bridge a camera image

Add a second bridge specification. Edit `launch/bridge.launch.py`:

```python
arguments=[
    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
    "/world/apriltag_world/create"
    "@ros_gz_interfaces/srv/SpawnEntity",
    "/camera@sensor_msgs/msg/Image[gz.msgs.Image",
    "/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
],
```

Add a camera sensor to the world. In `worlds/apriltag.sdf`, before
`</world>`, append:

```xml
    <model name="dummy_camera">
      <pose>0 0 2 0 1.5707963 0</pose>
      <static>true</static>
      <link name="link">
        <sensor name="camera" type="camera">
          <topic>camera</topic>
          <update_rate>30</update_rate>
          <camera>
            <horizontal_fov>1.047</horizontal_fov>
            <image>
              <width>640</width>
              <height>480</height>
            </image>
            <clip><near>0.1</near><far>100</far></clip>
          </camera>
          <always_on>true</always_on>
        </sensor>
      </link>
    </model>
```

A standalone camera floating at `z = 2 m` pitched 90° to look
straight down. Restart Gazebo with the new world. Restart the bridge.

```bash
$ ros2 topic hz /camera
average rate: 30.000
```

```bash
$ rqt_image_view /camera
```

Expected: a top-down view of the world. You should see the AprilTag
below the floating camera.

## Do this — Step 7: How MRS does it

MRS does not make you write bridge manifests by hand. Its top-level
launch file (`simulation.launch.py`, which you will encounter in
Chapter 8) includes the bridge as a subnode and sets the clock,
entity-creation, and entity-removal specs:

```python
bridge = Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    arguments=[
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/world/default/create@ros_gz_interfaces/srv/SpawnEntity',
        '/world/default/remove@ros_gz_interfaces/srv/DeleteEntity',
    ],
    # ...
)
```

The rest — camera topics, IMU, ranger — are handled by the
`mrs_drone_spawner` per-drone, which adds the right bridge
specifications dynamically when a drone is spawned. You do not manage
them manually.

## What can go wrong

### `parameter_bridge` crashes on startup

Typo in a spec. Read the error carefully — it names the offending
spec. Common typos: one `[` instead of `[gz.msgs.`, wrong ROS type
name, missing `msg/` or `srv/` in the ROS type.

### `/clock` appears but rate is 0

Gazebo is paused. Click play.

### `/clock` appears but my node still uses wall time

You forgot `--ros-args -p use_sim_time:=true` (or set it to `false`).
Check with `ros2 param get /your_node use_sim_time`.

### Image rate is 30 Hz in Gazebo but much lower in ROS 2

Serialization overhead + a slow middleware. If you are on Fast DDS
this is usually fine; on Zenoh with image topics you sometimes see
jitter. For debug viewing, `rqt_image_view` is most forgiving.

### Bridge reports `Bridge TOPIC_NAME (ROS_TYPE, GZ_TYPE) failed to find a valid pair`

Your Gazebo-side topic does not exist. Run `gz topic -l` to see
what topics Gazebo actually publishes. Usually a typo in the sensor
plugin's `<topic>` tag.

## Checkpoint

```
apriltag_landing/
├── launch/
│   ├── bridge.launch.py        ← new
│   └── bringup.launch.py
└── worlds/
    └── apriltag.sdf            ← now has a top-down camera
```

You can:

- Run a ROS-Gazebo bridge.
- Bridge topics, services, and choose the right direction operator.
- Run a node on sim time.
- Diagnose a non-flowing bridge.

Chapter 7 replaces the floating camera with a real drone whose own
downward camera we will use for tag detection.
