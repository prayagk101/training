# Chapter 4 — TF2 from Scratch

## Goal

Understand TF2 as a timestamped graph of coordinate frames. Build a
three-frame tree (`world → uav1/base_link → uav1/camera`), publish one
transform statically and one dynamically, and look the composite
transform up from C++. Along the way, meet every common TF2 exception
and what each one means.

## What you will understand by the end

- Why coordinates alone are not enough — the role of frames.
- The TF2 graph: directed, rooted, timestamped.
- Static transforms vs dynamic broadcasters: when to use which.
- How `lookupTransform` traverses the graph.
- The five exceptions you will encounter, by name, and their fixes.
- The camera-optical-frame convention (setup for Chapter 11).

## Theory

### A point is meaningless without a frame

The triple `(3.2, -0.1, 0.8)` tells you nothing. Three point two metres
from what? Measured along which axis? Call the same position `(3.2,
-0.1, 0.8) in world` and you have enough information. The word after
`in` is the **frame of reference**.

A frame is just a name. Under the name sits a coordinate system with a
chosen origin and axis orientation. In robotics, coordinates almost
never stand alone — they travel with their frame like a last name.

### TF2 is a graph of frames connected by transforms

Every pair of frames that can be related to each other is connected in
a graph by a **transform**: a translation plus a rotation that says
"to go from frame A to frame B, rotate by this and translate by that".
The graph is **directed** — a transform has a parent frame and a child
frame — and **rooted**: one frame is the global ancestor. In robot
systems this root is typically `world` or `map`.

For a drone carrying a camera, the tree looks like:

```
world
 └── uav1/base_link          (where the drone is in the world)
      └── uav1/camera_link   (where the camera is on the drone)
           └── uav1/camera_optical   (image-plane convention)
```

The edges are the transforms. If you can look them up, you can answer
"given a point measured by the camera, where is it in the world?".

### Timestamps

TF2's key insight over simpler transform libraries: **transforms are
timestamped**. Every broadcast transform carries a timestamp. When you
ask for a point's position in another frame *at time t*, TF2 looks up
the transforms valid at time t — interpolating between neighboring
timestamps if necessary.

This matters because sensors and controllers run at different rates.
The camera publishes an image with timestamp t; meanwhile the drone
has moved. Transforming a detection from the camera frame to the world
frame without accounting for the drone's motion at that instant gives
you a smeared answer. TF2 does it right by default.

### Static vs dynamic

- A **static transform** does not change over time. The position of the
  camera on the drone's body is static — bolted on. You publish it
  once at startup.
- A **dynamic transform** changes over time and is broadcast
  repeatedly. The drone's position in the world is dynamic — it flies.
  The estimation_manager publishes it at high rate.

TF2 stores dynamic transforms in a time-indexed buffer (default 10
seconds). Static ones live forever once published.

## What we are building

Three frames, three nodes:

- A static transform publisher that says `world → uav1/base_link` is
  at `(0, 0, 1.5)` (a stationary drone at 1.5 m altitude).
- A C++ node that dynamically broadcasts `uav1/base_link →
  uav1/camera_optical` with a pitch of 90° (camera pointing straight
  down).
- A C++ node that, once per second, looks up `world →
  uav1/camera_optical` and prints it.

## Do this — Step 1: Add dependencies

Open `package.xml` and add:

```xml
<depend>tf2</depend>
<depend>tf2_ros</depend>
<depend>tf2_geometry_msgs</depend>
```

Open `CMakeLists.txt` and, below the existing `find_package(...)`
lines, add:

```cmake
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
```

## Do this — Step 2: Write the dynamic broadcaster

Create `src/camera_tf_broadcaster.cpp`:

```cpp
#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>

using namespace std::chrono_literals;

class CameraTfBroadcaster : public rclcpp::Node
{
public:
  CameraTfBroadcaster() : Node("camera_tf_broadcaster")
  {
    broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    timer_ = this->create_wall_timer(
        100ms, [this]() { this->broadcast(); });
    RCLCPP_INFO(this->get_logger(), "broadcasting uav1/camera_optical at 10 Hz");
  }

private:
  void broadcast()
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp    = this->get_clock()->now();
    t.header.frame_id = "uav1/base_link";
    t.child_frame_id  = "uav1/camera_optical";

    // Camera bolted 10 cm below base_link.
    t.transform.translation.x = 0.0;
    t.transform.translation.y = 0.0;
    t.transform.translation.z = -0.10;

    // Rotate so camera z-axis points along drone -z (straight down),
    // camera x along drone +y, camera y along drone +x. This is the
    // "optical frame" convention we will justify in Chapter 11.
    tf2::Quaternion q;
    q.setRPY(-M_PI / 2, 0.0, -M_PI / 2);
    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    broadcaster_->sendTransform(t);
  }

  std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraTfBroadcaster>());
  rclcpp::shutdown();
  return 0;
}
```

Line by line:

- **`tf2_ros::TransformBroadcaster`** — the object that publishes
  transforms to the `/tf` topic. Construct it with `this` (the node)
  so it uses the node's clock and logger.
- **`TransformStamped`** — the wire format of a single transform. It
  bundles a header (stamp + parent frame), a child frame id, a
  translation, and a rotation (as a quaternion).
- **`q.setRPY(roll, pitch, yaw)`** — creates a quaternion from
  roll-pitch-yaw angles (rotations around x, y, z). Here we rotate
  so the camera's z-axis ends up pointing along the drone's -z
  (forward along lens = downward in the world).
- **The `-10 cm` z-translation** — camera hangs below the drone body.

> **Note** — Even though the camera is physically static on the drone,
> we broadcast it dynamically here so you practice with the broadcaster
> API. In Chapter 5 we'll see the `static_transform_publisher`
> shortcut and when to use each.

## Do this — Step 3: Write the lookup node

Create `src/tf_listener.cpp`:

```cpp
#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

using namespace std::chrono_literals;

class TfListener : public rclcpp::Node
{
public:
  TfListener() : Node("tf_listener")
  {
    buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
    timer_    = this->create_wall_timer(
        1s, [this]() { this->lookup(); });
  }

private:
  void lookup()
  {
    try {
      auto t = buffer_->lookupTransform(
          "world", "uav1/camera_optical", tf2::TimePointZero);
      RCLCPP_INFO(this->get_logger(),
                  "world -> camera_optical: t=(%.2f, %.2f, %.2f)",
                  t.transform.translation.x,
                  t.transform.translation.y,
                  t.transform.translation.z);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "lookup failed: %s", ex.what());
    }
  }

  std::unique_ptr<tf2_ros::Buffer>            buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::TimerBase::SharedPtr                timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TfListener>());
  rclcpp::shutdown();
  return 0;
}
```

New pieces:

- **`tf2_ros::Buffer`** — the in-memory store of transforms. Takes a
  clock so it can time-stamp incoming transforms against the same
  time source the node uses.
- **`tf2_ros::TransformListener`** — subscribes to `/tf` and `/tf_static`
  and pushes incoming transforms into the buffer. Create it once and
  hold it as a member; if it goes out of scope, your buffer stops
  filling.
- **`lookupTransform("world", "uav1/camera_optical", tf2::TimePointZero)`**
  — asks "where is `uav1/camera_optical` in the `world` frame?".
  `TimePointZero` means "latest available"; you can pass a concrete
  timestamp when you need to align with a specific sensor reading.

The direction of arguments trips everybody once: `lookupTransform(a, b,
...)` returns the transform that **maps a point from b into a**. Read
it as "express b's pose in a's frame".

## Do this — Step 4: Add executables to CMake

In `CMakeLists.txt`, below the existing executables:

```cmake
add_executable(camera_tf_broadcaster src/camera_tf_broadcaster.cpp)
ament_target_dependencies(camera_tf_broadcaster
  rclcpp tf2 tf2_ros geometry_msgs)

add_executable(tf_listener src/tf_listener.cpp)
ament_target_dependencies(tf_listener
  rclcpp tf2 tf2_ros geometry_msgs)
```

And add both to the `install(TARGETS ...)` block.

## Do this — Step 5: Launch everything

Extend `launch/bringup.launch.py`. After the existing `trigger` node,
add:

```python
from launch.actions import DeclareLaunchArgument
# (already imported)

static_tf = Node(
    package="tf2_ros",
    executable="static_transform_publisher",
    name="world_to_uav",
    arguments=[
        "--x", "0", "--y", "0", "--z", "1.5",
        "--roll", "0", "--pitch", "0", "--yaw", "0",
        "--frame-id", "world",
        "--child-frame-id", "uav1/base_link",
    ],
)

camera_tf = Node(
    package="apriltag_landing",
    executable="camera_tf_broadcaster",
    name="camera_tf_broadcaster",
    output="screen",
)

listener = Node(
    package="apriltag_landing",
    executable="tf_listener",
    name="tf_listener",
    output="screen",
)
```

And extend the returned list:

```python
return LaunchDescription([
    rate_arg,
    publisher,
    listener,           # the UavStatus listener from Ch 2, still here
    trigger,
    static_tf,
    camera_tf,
    # rename the next one to avoid shadowing
    # (see the next Pitfall box)
])
```

> **Pitfall** — You now have two nodes named `listener` in Python scope.
> Rename one (for example `tf_listen_node = Node(...)`) before adding
> both to the `LaunchDescription`. Python does not warn about the
> shadow; launch will happily run whichever assignment was last.

Rebuild and launch:

```bash
$ cd ~/ros2_book_ws
$ colcon build --symlink-install
$ source install/setup.bash
$ ros2 launch apriltag_landing bringup.launch.py
```

Expected (interleaved):

```
[camera_tf_broadcaster-5]: broadcasting uav1/camera_optical at 10 Hz
[tf_listener-6]: world -> camera_optical: t=(0.00, 0.00, 1.40)
[tf_listener-6]: world -> camera_optical: t=(0.00, 0.00, 1.40)
```

Why 1.40? The drone is at 1.5 m (static transform), the camera hangs
10 cm below (dynamic transform). `world → camera_optical` composes
the two: `1.5 + (-0.10) = 1.40`. TF2 composed the chain for you.

## Do this — Step 6: Inspect the tree

In another terminal:

```bash
$ ros2 run tf2_tools view_frames
```

Expected:

```
Listening to tf data during 5 seconds...
Generating graph...
Saved as frames_<timestamp>.pdf
```

Open the PDF. You should see a tree rooted at `world` with `uav1/base_link`
and `uav1/camera_optical` hanging off. Each edge is annotated with the
broadcasting node's name and the publish rate.

```bash
$ ros2 topic echo /tf --once
```

Expected (abridged):

```
transforms:
- header:
    stamp:
      sec: 1716...
      nanosec: ...
    frame_id: uav1/base_link
  child_frame_id: uav1/camera_optical
  transform:
    translation: {x: 0.0, y: 0.0, z: -0.1}
    rotation: {x: -0.5, y: 0.5, z: -0.5, w: 0.5}
```

The quaternion `(-0.5, 0.5, -0.5, 0.5)` is the canonical optical-frame
rotation. You will see it everywhere.

## The five TF2 exceptions

When `lookupTransform` fails, it throws a specific subclass of
`tf2::TransformException`. Catch the base class and print `.what()` —
the message tells you which case.

### `LookupException`

"frame X does not exist". Cause: nothing has broadcast the named
frame yet, or you misspelled it. Fix: run `view_frames`, check
spelling.

### `ConnectivityException`

Both frames exist, but there is no path between them. Cause: two
disjoint trees (common when two robots publish into separate roots
`robot1/odom` and `robot2/odom` without a common ancestor).

### `ExtrapolationException`

The requested time is outside the buffer. Two flavors:

- *Into the past*: the buffer's oldest stamp is newer than your
  request. You asked for a time that has already been evicted.
- *Into the future*: the newest stamp is older than your request.
  Common when Gazebo is paused and simulated time freezes; your node
  keeps asking for "now" but TF is frozen in the past.

Fix: pass `tf2::TimePointZero` to get the latest available, or use a
timestamp that came from a message you received (so the transform you
are looking up was definitely published before the message).

### `InvalidArgumentException`

You passed a malformed frame name (empty string, contains spaces).
Check your inputs.

### `TimeoutException`

You used the overload with a timeout and the transform did not appear
in time. Either increase the timeout or fix the upstream publisher.

## The camera-optical-frame convention

Look back at the `setRPY(-π/2, 0, -π/2)` in the broadcaster. Why that
specific rotation?

Robotics convention: **body frame** has `x` forward, `y` left, `z` up.

Image-processing convention: **optical frame** has `x` right in the
image, `y` down in the image, `z` out of the lens (into the scene).

To convert body-down-facing camera axes to optical axes:

- Camera-optical `z` (out of lens) = body `-z` (down).
- Camera-optical `x` (image right) = body `-y` (right).
- Camera-optical `y` (image down) = body `x` (forward) — which becomes
  `-x` because images have `y` increasing downward.

That is exactly `roll = -π/2`, `pitch = 0`, `yaw = -π/2`. The
`apriltag_ros` output you will meet in Chapter 12, and every OpenCV
function, assumes the optical convention. Publishing the optical
transform at the edge of your camera subsystem and working in optical
coordinates from there down is the clean path.

## What can go wrong

### `lookup failed: "uav1/camera_optical" passed to lookupTransform argument source_frame does not exist`

The broadcaster has not started yet, or is running in a different
`ROS_DOMAIN_ID`. Check the launch log; make sure
`camera_tf_broadcaster` actually launched.

### `view_frames` PDF shows only `world`

The listener subscribed to `/tf` and `/tf_static`, but no broadcaster
has published yet. Wait 5 seconds after launching before running
`view_frames`, or check that the broadcaster node is in the tree with
`ros2 node list`.

### Transforms look correct but Rviz refuses to display them

Rviz needs a **fixed frame** that exists in the TF tree. Set
`Global Options → Fixed Frame` to `world` (or any frame you
broadcast), not the default `map`.

### `rotation must be a unit quaternion` warnings spam

You built a quaternion by hand without normalizing. Always use
`tf2::Quaternion::setRPY(...)` or call `q.normalize()` before
assignment. Non-unit quaternions propagate silent errors into every
transform downstream.

## Checkpoint

```
apriltag_landing/
├── src/
│   ├── camera_tf_broadcaster.cpp    ← new
│   ├── tf_listener.cpp              ← new
│   └── ... (ch 1-3 files)
├── launch/
│   └── bringup.launch.py            ← expanded
└── ...
```

You can:

- Publish static and dynamic transforms.
- Look up composed transforms across a multi-level TF tree.
- Read `view_frames` output.
- Recognize and fix each TF2 exception by name.

In Part III we leave the toy world. Chapter 5 introduces Gazebo
Harmonic, and we build the actual AprilTag model that will sit on the
ground in every subsequent chapter.
