# Chapter 12 — AprilTag Detection

## Goal

Run `apriltag_ros` against the Bluefox camera feed, configure it so that
every detected tag becomes a TF frame, and verify the tag's pose by
looking it up from C++. By the end, TF has a live
`uav1/bluefox_down/optical → apriltag_36h11_id0` transform whenever the
drone is over the tag.

## What you will understand by the end

- What an AprilTag family is (`36h11`, `25h9`, ...) and why we pick
  `36h11`.
- The detector pipeline: decimate → threshold → quad detection →
  code decode → hamming check.
- `apriltag_ros` parameters: `size`, `max_hamming`,
  `pose_estimation_method`, the `tag.ids` / `tag.frames` / `tag.sizes`
  triplet.
- How `pose_estimation_method: "pnp"` adds a TF broadcaster to the
  detector node.
- How to tune detector parameters when the tag is at the edge of
  visibility (high altitude, motion blur).

## Theory

### What is an AprilTag?

An AprilTag is a square black-and-white fiducial marker designed to be
localized and identified robustly from a single image. It is the
open-source cousin of an ArUco marker and a QR code's distant
engineering ancestor.

Three things distinguish it:

1. **A family**. A family is a codebook of valid bit patterns. `36h11`
   means "a 6×6 grid of bits (36 bits) with Hamming distance 11
   between any two valid codes". High Hamming distance → more error
   correction → fewer false positives.
2. **A border**. The one-bit black border around the data region makes
   quad detection fast: the detector hunts for black quadrilaterals
   first, then decodes what is inside.
3. **An ID**. Each tag in a family has a unique integer ID (0..N-1).
   Our world has one tag: ID `0`.

The family `36h11` has 587 unique tags. More than enough.

### The detection pipeline

`apriltag_ros` wraps the reference C library. The pipeline, per frame:

1. **Convert to gray**. RGB → luminance.
2. **Decimate**. Downsample by an integer factor (`decimate: 2.0` is
   common) to run the detector on a smaller image. Speeds things up at
   the cost of minimum detectable tag size.
3. **Threshold**. Adaptive binarization produces a black-and-white
   image.
4. **Find quads**. Hunt connected components, fit quadrilaterals.
5. **Decode**. For each quad, read the 6×6 grid and look it up in the
   family's codebook.
6. **Hamming check**. If the decoded bits are within `max_hamming`
   bits of a valid code, accept.
7. **Refine**. Sub-pixel refinement of corner coordinates.
8. **(Optional) Pose estimation**. Given the tag's `size` (edge length
   in meters) and the camera's `K`, run `solvePnP` to compute the
   tag's 6-DOF pose in camera-optical frame.

Output: an array of detections, each with an ID, the four corner
pixels, a decision margin (confidence), and optionally a pose.

### Why PnP here

In Chapter 11 we said: for a downward camera at known altitude, the
unproject shortcut beats `solvePnP`. True for our landing math — but
`apriltag_ros` runs PnP internally when asked, and it is cheap (four
corners, one call). The benefit is that enabling PnP causes the
detector to **publish a TF frame per tag**, and TF-based lookups are
the simplest possible interface for the landing node.

So: we enable PnP in the detector for the TF convenience, not because
we need the full pose accuracy.

### The frame that gets published

With `pose_estimation_method: "pnp"` and `frames: ["apriltag_36h11_id0"]`
for tag ID `0`, the detector publishes:

```
parent:   <CameraInfo.header.frame_id>   (i.e. uav1/bluefox_down/optical)
child:    apriltag_36h11_id0
```

Every detection tick. If no detection in this frame, no publish → the
transform ages. TF listener with a `tf2::TimePointZero` query returns
the latest, whenever it was.

## What we are building

One piece of configuration and one utility node:

1. `apriltag_params.yaml` — tells `apriltag_ros` the family, the tag
   size, and the frame name.
2. A C++ node `tag_lookup` that looks up `apriltag_36h11_id0` in TF
   every second and prints its pose in the odom frame.

Chapter 13's landing node will do exactly the same lookup in a timer,
then convert "tag pose in odom" into a setpoint.

## Do this — Step 1: Install `apriltag_ros`

```bash
$ sudo apt install ros-jazzy-apriltag-ros ros-jazzy-apriltag
```

Check:

```bash
$ ros2 pkg prefix apriltag_ros
/opt/ros/jazzy
```

## Do this — Step 2: Write the parameters

Create `config/apriltag_params.yaml` in your `apriltag_landing`
package:

```yaml
/**:
  ros__parameters:
    image_transport: "raw"
    family: "36h11"
    size: 0.6                    # tag edge length, meters
    max_hamming: 0
    detector:
      threads: 2
      decimate: 1.0
      blur: 0.0
      refine: true
      sharpening: 0.25
      debug: false
    pose_estimation_method: "pnp"
    tag:
      ids:    [0]
      frames: ["apriltag_36h11_id0"]
      sizes:  [0.6]
```

Reading it:

- **`family: "36h11"`** — matches the texture on the Gazebo plane
  (Chapter 5).
- **`size: 0.6`** — the tag is 60 cm on a side in our world SDF. Must
  match the physical size; wrong `size` → wrong `Z` in the tag pose.
- **`max_hamming: 0`** — require an exact decode. Simulator images are
  noise-free, so zero hamming is fine. In the real world, `1` is
  common.
- **`decimate: 1.0`** — do not downsample. The Bluefox is already
  small (752×480). Decimating would cost us accuracy at altitude.
- **`pose_estimation_method: "pnp"`** — enables the TF publisher.
- **`tag.ids / frames / sizes`** — a parallel triplet. For every ID
  you want to detect, name its TF frame and edge length.

Add to `CMakeLists.txt` so the YAML is installed:

```cmake
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)
```

## Do this — Step 3: Launch the detector

Extend your `bringup.launch.py` (from Chapter 3) with an `apriltag_ros`
node. The snippet:

```python
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

apriltag_params = os.path.join(
    get_package_share_directory('apriltag_landing'),
    'config', 'apriltag_params.yaml')

Node(
    package='apriltag_ros',
    executable='apriltag_node',
    name='apriltag_node',
    remappings=[
        ('image_rect',  '/uav1/bluefox_down/image_raw'),
        ('camera_info', '/uav1/bluefox_down/camera_info'),
    ],
    parameters=[apriltag_params],
    output='screen',
),
```

Two remappings:

- **`image_rect → image_raw`**. Our simulated camera has zero
  distortion (Chapter 11), so raw *is* rectified. For a real camera
  you would insert an `image_proc` rectify node in between.
- **`camera_info → /uav1/bluefox_down/camera_info`**. The detector
  needs K to compute the tag pose.

Rebuild, source, and launch:

```bash
$ colcon build --packages-select apriltag_landing
$ source install/setup.bash
$ ros2 launch apriltag_landing bringup.launch.py
```

Expected (among your own nodes):

```
[apriltag_node]: Loading parameters from file...
[apriltag_node]: Subscribing to image_rect with raw transport
[apriltag_node]: Publishing detections on /detections
```

## Do this — Step 4: See detections

With the drone hovering over the tag (take off if you have not):

```bash
$ ros2 topic echo /detections --once
```

Expected (abridged):

```yaml
header:
  frame_id: uav1/bluefox_down/optical
  stamp: {sec: 412, nanosec: 200000000}
detections:
- family: "36h11"
  id: 0
  hamming: 0
  decision_margin: 128.4
  centre: {x: 398.2, y: 271.5}
  corners: [...]
  homography: [...]
  goodness: 0.0
  pose:
    position: {x: 0.271, y: 0.140, z: 1.48}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
```

Interpret:

- **`id: 0`** — our tag.
- **`decision_margin: 128`** — much larger than zero; the decode is
  confident. Below ~20 suggests tune issues.
- **`centre: (398, 271)`** — pixel location; unproject of this with
  altitude `z=1.48` would give `(0.270, 0.140, 1.48)`, matching the
  PnP pose.
- **`pose`** — the tag pose in camera-optical, with orientation
  near-identity because the tag is flat and square to the camera.

## Do this — Step 5: Inspect the TF frame

```bash
$ ros2 run tf2_ros tf2_echo uav1/bluefox_down/optical apriltag_36h11_id0
```

Expected every 30 ms while a detection is live:

```
At time 413.234
- Translation: [0.271, 0.140, 1.480]
- Rotation: in Quaternion [0.000, 0.000, 0.000, 1.000]
```

Move the drone sideways — the translation updates. Fly off the tag —
`tf2_echo` starts reporting the cached value (it does not clear on
missing detections; it simply ages). This is fine for the landing node,
which only acts when the tag is visible *and* the timestamp is fresh
enough.

Open `rqt_tf_tree`:

```bash
$ ros2 run rqt_tf_tree rqt_tf_tree
```

You will see a new branch:

```
uav1/bluefox_down/optical
 └── apriltag_36h11_id0
```

Hanging off the optical frame, updating at the camera frame rate.

## Do this — Step 6: Look up the tag from C++

Create `src/tag_lookup.cpp`:

```cpp
#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

using namespace std::chrono_literals;

class TagLookup : public rclcpp::Node
{
public:
  TagLookup() : Node("tag_lookup")
  {
    tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    timer_ = this->create_wall_timer(
        1s, [this]() { this->lookup(); });
  }

private:
  void lookup()
  {
    try {
      auto t = tf_buffer_->lookupTransform(
          "uav1/gps_origin",        // target: odom frame
          "apriltag_36h11_id0",     // source: the tag
          tf2::TimePointZero);      // "latest available"

      const auto & p = t.transform.translation;
      RCLCPP_INFO(this->get_logger(),
                  "tag in odom: (%.2f, %.2f, %.2f) at stamp %d.%u",
                  p.x, p.y, p.z,
                  t.header.stamp.sec, t.header.stamp.nanosec);
    }
    catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "no tag yet: %s", ex.what());
    }
  }

  std::unique_ptr<tf2_ros::Buffer>            tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr                timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TagLookup>());
  rclcpp::shutdown();
  return 0;
}
```

The pattern is exactly Chapter 4's `tf_listener`:

- Make a `Buffer` and a `TransformListener`. The listener subscribes
  to `/tf` and `/tf_static` in the background and fills the buffer.
- In a timer, call `lookupTransform(target, source, time)`. The buffer
  composes the chain `gps_origin → fcu → bluefox_down → optical →
  apriltag_36h11_id0` and returns the net transform.
- Catch `TransformException` for the "no data yet" case.

Add to `CMakeLists.txt`:

```cmake
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(tag_lookup src/tag_lookup.cpp)
ament_target_dependencies(tag_lookup
  rclcpp tf2_ros geometry_msgs)

install(TARGETS tag_lookup DESTINATION lib/${PROJECT_NAME})
```

Rebuild and run:

```bash
$ colcon build --packages-select apriltag_landing
$ source install/setup.bash
$ ros2 run apriltag_landing tag_lookup
```

Expected:

```
[tag_lookup]: tag in odom: (3.00, 0.01, 0.05) at stamp 418.200000000
```

The tag is at `(3, 0, 0)` in our world SDF, so `(3.00, 0.01, 0.05)` is
the correct answer, up to small numerical/mounting offsets. This is
the exact number the landing node will aim for.

## Do this — Step 7: Watch staleness

Fly the drone away from the tag (publish a `reference` with
`x=0, y=0`) and keep `tag_lookup` running. The values keep coming —
but the timestamp freezes at whatever it was when the last detection
happened.

```
[tag_lookup]: tag in odom: (3.00, 0.01, 0.05) at stamp 418.200000000
[tag_lookup]: tag in odom: (3.00, 0.01, 0.05) at stamp 418.200000000
[tag_lookup]: tag in odom: (3.00, 0.01, 0.05) at stamp 418.200000000
```

Same stamp, minute after minute. The landing node has to check
staleness explicitly:

```cpp
auto age = this->now() - rclcpp::Time(t.header.stamp);
if (age > rclcpp::Duration(1, 0)) { /* too old, ignore */ }
```

We will see this in Chapter 13.

## Tuning for edge-of-visibility

In the simulator the tag detects reliably up to ~5 m altitude. Beyond
that, the tag occupies few pixels and the decode fails. Two knobs help:

- **`decimate: 1.0`** (no downsampling) — we already have this.
- **`sharpening: 0.25`** — boosts edge contrast before decoding.
  Raising to `0.5` helps at altitude; higher introduces ringing.

For real-camera motion blur, lower camera exposure and raise gain in
the driver. This is outside scope.

## What can go wrong

### `apriltag_node` starts but publishes no detections

Open `rqt_image_view /uav1/bluefox_down/image_raw` and confirm the tag
is in frame, sharp, and well-lit. If it looks fine but detections is
empty, check `decision_margin` — if the few detections that come
through have margins in single digits, the tag is too small or too
blurry. Take off lower; raise `sharpening`.

### Detections arrive but the TF frame does not appear

`pose_estimation_method` is not set to `"pnp"`, or `tag.ids /
frames / sizes` are missing/mismatched. Double-check that the three
arrays are the same length.

### The tag pose flips 180° randomly

Classic PnP ambiguity. For nearly head-on views of a planar tag, two
poses satisfy the projection equations equally well, and `solvePnP`
picks arbitrarily. For a downward camera looking straight at a flat
tag, this happens often. The workaround: ignore the orientation from
the detector; use only the position, and use the drone's heading as
the tag heading (the tag is axis-aligned in our world). Chapter 13
does this.

### `tag_lookup` says `Lookup would require extrapolation into the past`

The tag frame is older than the TF buffer's cache (default 10 s). The
drone is not seeing the tag right now. Either fly over the tag, or
increase the buffer cache.

### `tag_lookup` returns `(0, 0, 0)`

The lookup target and source are the same frame, or the chain
degenerates. Check `ros2 run tf2_tools view_frames` — the chain
`gps_origin → ... → apriltag_36h11_id0` should exist end-to-end.

### The detector CPU pegs at 100%

`decimate: 2.0` and `threads: 4`. At 30 Hz on our small image the
detector should be a few percent CPU. If it is pegged, some upstream
consumer is piling up frames — check `ros2 topic hz /detections`.

## Checkpoint

System state:

- `apriltag_node` running, subscribed to the Bluefox feed.
- `/detections` publishing at ~30 Hz when the tag is in frame.
- TF tree contains `uav1/bluefox_down/optical → apriltag_36h11_id0`.
- `tag_lookup` prints the tag pose in `uav1/gps_origin` — `(3, 0, 0)`
  in our world, confirmed end-to-end.

You now have every ingredient the landing node needs:

- A way to know where the tag is (`tag_lookup`'s pattern).
- A way to command the drone (`fly_reference`'s pattern).
- A way to land (the `uav_manager/land` service).
- A rule for when to switch (tag close enough → land).

Chapter 13 assembles these into the landing node — the capstone.
