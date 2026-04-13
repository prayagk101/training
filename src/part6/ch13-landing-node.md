# Chapter 13 — Writing the Landing Node

## Goal

Write, in C++, the node that autonomously lands the drone on the
AprilTag. Build it up in six passes, each runnable. By the end you
have a single `landing_node` executable that, once the drone is
airborne, flies it over the tag and lands.

## What you will understand by the end

- How to compose the rclcpp APIs from previous chapters into a
  complete autonomous behavior.
- When and how to gate actions on state (odom received, tag seen,
  arrived over target).
- Why publishing a reference continuously is more robust than calling
  `goto` once.
- How to handle stale TF data safely.
- How to structure a ROS 2 C++ node so it stays readable past 200
  lines.

## Design overview

The node holds four pieces of state:

- **`altitude_`** — latest `z` from odometry. Needed for descent
  decisions.
- **`drone_xy_`** — latest `(x, y)` from odometry. Needed for the
  arrival check.
- **`target_xy_`** — the tag's `(x, y)` in the odom frame, **latched**
  the first time we see the tag. Latching avoids chasing a noisy tag
  once we are close.
- **`phase_`** — `SEARCHING`, `APPROACHING`, `LANDING`. One enum,
  three possible values.

Two timers:

- **20 Hz publisher** — emits `ReferenceStamped` whenever we have a
  target. Continuous publishing is the right pattern under Zenoh
  (Chapter 10).
- **2 Hz logic** — polls TF for the tag, updates `target_xy_`, checks
  arrival, calls `land` when ready.

One service client: `uav_manager/land`, called once, at the end.

That's it. No threads, no locks, no callback groups beyond the
defaults.

## Pass 1 — Skeleton

Start with an empty node that subscribes to odometry and confirms
messages arrive.

Create `src/landing_node.cpp`:

```cpp
#include <chrono>
#include <memory>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>

using namespace std::chrono_literals;

class LandingNode : public rclcpp::Node
{
public:
  LandingNode() : Node("landing_node")
  {
    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/uav1/estimation_manager/odom_main", 10,
        [this](nav_msgs::msg::Odometry::SharedPtr m) {
          altitude_     = m->pose.pose.position.z;
          drone_x_      = m->pose.pose.position.x;
          drone_y_      = m->pose.pose.position.y;
        });

    tick_ = this->create_wall_timer(
        500ms, [this]() { this->tick(); });

    RCLCPP_INFO(this->get_logger(), "landing_node started");
  }

private:
  void tick()
  {
    if (!altitude_) {
      RCLCPP_INFO(this->get_logger(), "waiting for odometry...");
      return;
    }
    RCLCPP_INFO(this->get_logger(),
                "drone at (%.2f, %.2f, %.2f)",
                *drone_x_, *drone_y_, *altitude_);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::TimerBase::SharedPtr                             tick_;

  std::optional<double> altitude_;
  std::optional<double> drone_x_, drone_y_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LandingNode>());
  rclcpp::shutdown();
  return 0;
}
```

`CMakeLists.txt`:

```cmake
add_executable(landing_node src/landing_node.cpp)
ament_target_dependencies(landing_node
  rclcpp nav_msgs)
install(TARGETS landing_node DESTINATION lib/${PROJECT_NAME})
```

Build, run:

```bash
$ colcon build --packages-select apriltag_landing
$ source install/setup.bash
$ ros2 run apriltag_landing landing_node
```

Expected, with drone hovering:

```
[landing_node]: landing_node started
[landing_node]: drone at (0.01, -0.02, 1.50)
[landing_node]: drone at (0.01, -0.02, 1.50)
```

Nothing exciting, but odometry is flowing. Move on.

## Pass 2 — TF lookup of the tag

Add the tag lookup from Chapter 12. Log the tag position if seen.

Append includes:

```cpp
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
```

Add members:

```cpp
std::unique_ptr<tf2_ros::Buffer>            tf_buffer_;
std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
```

In the constructor, after the subscription:

```cpp
tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
```

Add a helper:

```cpp
std::optional<std::pair<double,double>> look_up_tag()
{
  try {
    auto t = tf_buffer_->lookupTransform(
        "uav1/gps_origin", "apriltag_36h11_id0",
        tf2::TimePointZero);

    auto age = this->now() - rclcpp::Time(t.header.stamp);
    if (age > rclcpp::Duration(1, 0)) return std::nullopt;

    return std::make_pair(
        t.transform.translation.x,
        t.transform.translation.y);
  }
  catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}
```

Two checks in one helper:

- The `try/catch` handles "TF never had the tag".
- The age check handles "TF has the tag but it is stale" — crucial
  after the drone flies off the tag.

Update `tick()`:

```cpp
void tick()
{
  if (!altitude_) return;

  auto tag = look_up_tag();
  if (tag) {
    RCLCPP_INFO(this->get_logger(),
                "tag at (%.2f, %.2f)", tag->first, tag->second);
  } else {
    RCLCPP_INFO(this->get_logger(), "no tag");
  }
}
```

Update `CMakeLists.txt`:

```cmake
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
ament_target_dependencies(landing_node
  rclcpp nav_msgs tf2_ros geometry_msgs)
```

Rebuild, run. Take off and fly over the tag. Expected:

```
[landing_node]: no tag
[landing_node]: no tag
[landing_node]: tag at (3.00, 0.00)
[landing_node]: tag at (3.00, 0.00)
```

## Pass 3 — The reference publisher

Add a publisher that emits a `ReferenceStamped` at 20 Hz. For now,
make it a no-op: publish the drone's *current* position, so it
commands "stay put".

Include:

```cpp
#include <mrs_msgs/msg/reference_stamped.hpp>
using mrs_msgs::msg::ReferenceStamped;
```

Add member:

```cpp
rclcpp::Publisher<ReferenceStamped>::SharedPtr pub_ref_;
rclcpp::TimerBase::SharedPtr                   pub_timer_;
```

In the constructor:

```cpp
pub_ref_ = this->create_publisher<ReferenceStamped>(
    "/uav1/control_manager/reference", 10);

pub_timer_ = this->create_wall_timer(
    50ms, [this]() { this->publish_reference(); });
```

The publisher function:

```cpp
void publish_reference()
{
  if (!altitude_) return;

  ReferenceStamped msg;
  msg.header.stamp    = this->now();
  msg.header.frame_id = "uav1/gps_origin";
  msg.reference.position.x = *drone_x_;
  msg.reference.position.y = *drone_y_;
  msg.reference.position.z = *altitude_;
  msg.reference.heading    = 0.0;
  pub_ref_->publish(msg);
}
```

`CMakeLists.txt`:

```cmake
find_package(mrs_msgs REQUIRED)
ament_target_dependencies(landing_node
  rclcpp nav_msgs tf2_ros geometry_msgs mrs_msgs)
target_link_libraries(landing_node "${cpp_typesupport_target}")
```

Run. Watch the drone: it continues to hover where it is. Confirm the
rate:

```bash
$ ros2 topic hz /uav1/control_manager/reference
average rate: 20.000
```

Pass 3 commands the tracker to "stay". Pass 4 makes it fly somewhere.

## Pass 4 — Latch the target, aim at it

Introduce the phases and the target:

```cpp
enum class Phase { SEARCHING, APPROACHING, LANDING };

Phase phase_ = Phase::SEARCHING;
std::optional<std::pair<double,double>> target_xy_;
```

Pick an approach altitude — we hold `z = APPROACH_ALT` until close,
then switch to LAND which calls the uav_manager service:

```cpp
static constexpr double APPROACH_ALT    = 1.5;   // hold this during approach
static constexpr double ARRIVAL_RADIUS  = 0.3;   // meters
```

Rewrite `tick()` to update the target and advance the phase:

```cpp
void tick()
{
  if (!altitude_) return;

  if (phase_ == Phase::SEARCHING) {
    auto tag = look_up_tag();
    if (!tag) {
      RCLCPP_INFO(this->get_logger(), "SEARCHING — no tag yet");
      return;
    }
    target_xy_ = tag;
    phase_     = Phase::APPROACHING;
    RCLCPP_INFO(this->get_logger(),
                "SEARCHING -> APPROACHING, target (%.2f, %.2f)",
                tag->first, tag->second);
    return;
  }

  if (phase_ == Phase::APPROACHING) {
    double dx = *drone_x_ - target_xy_->first;
    double dy = *drone_y_ - target_xy_->second;
    double d  = std::hypot(dx, dy);
    RCLCPP_INFO(this->get_logger(),
                "APPROACHING — horizontal distance %.2f m", d);
  }
}
```

Rewrite `publish_reference()` to emit the target when we have one:

```cpp
void publish_reference()
{
  if (!altitude_) return;

  ReferenceStamped msg;
  msg.header.stamp    = this->now();
  msg.header.frame_id = "uav1/gps_origin";
  msg.reference.heading    = 0.0;
  msg.reference.position.z = APPROACH_ALT;

  if (target_xy_) {
    msg.reference.position.x = target_xy_->first;
    msg.reference.position.y = target_xy_->second;
  } else {
    msg.reference.position.x = *drone_x_;
    msg.reference.position.y = *drone_y_;
  }

  pub_ref_->publish(msg);
}
```

Add `#include <cmath>` for `std::hypot`.

Run. The drone takes off, hovers, then when you (manually, in a
separate terminal) fly it over the tag to see it once, the landing
node latches the target and flies back to it. Expected:

```
[landing_node]: SEARCHING -> APPROACHING, target (3.00, 0.00)
[landing_node]: APPROACHING — horizontal distance 2.95 m
[landing_node]: APPROACHING — horizontal distance 1.82 m
[landing_node]: APPROACHING — horizontal distance 0.51 m
[landing_node]: APPROACHING — horizontal distance 0.08 m
```

Latching is important: once we see the tag, we commit. If we kept
re-reading the tag during descent, a one-frame outlier could send the
drone off course.

## Pass 5 — Arrival check

Add a transition from APPROACHING to LANDING when `d <
ARRIVAL_RADIUS`:

```cpp
if (phase_ == Phase::APPROACHING) {
  double dx = *drone_x_ - target_xy_->first;
  double dy = *drone_y_ - target_xy_->second;
  double d  = std::hypot(dx, dy);

  if (d < ARRIVAL_RADIUS) {
    phase_ = Phase::LANDING;
    RCLCPP_INFO(this->get_logger(),
                "APPROACHING -> LANDING (distance %.2f m)", d);
  } else {
    RCLCPP_INFO(this->get_logger(),
                "APPROACHING — horizontal distance %.2f m", d);
  }
  return;
}

if (phase_ == Phase::LANDING) {
  RCLCPP_INFO(this->get_logger(), "LANDING — would call service");
}
```

We are not calling the service yet — just verifying the state machine
reaches LANDING.

Run. Expected after the drone is near the tag:

```
[landing_node]: APPROACHING — horizontal distance 0.24 m
[landing_node]: APPROACHING -> LANDING (distance 0.24 m)
[landing_node]: LANDING — would call service
[landing_node]: LANDING — would call service
```

Good. Pass 6 wires in the service.

## Pass 6 — Call the land service

Include:

```cpp
#include <std_srvs/srv/trigger.hpp>
```

Member:

```cpp
rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr land_client_;
bool land_called_ = false;
```

Constructor:

```cpp
land_client_ = this->create_client<std_srvs::srv::Trigger>(
    "/uav1/uav_manager/land");
```

In the LANDING branch of `tick()`:

```cpp
if (phase_ == Phase::LANDING) {
  if (land_called_) {
    RCLCPP_INFO(this->get_logger(), "LANDING — service issued, waiting");
    return;
  }
  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  land_client_->async_send_request(
      req,
      [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture fut) {
        auto r = fut.get();
        RCLCPP_INFO(this->get_logger(),
                    "land service: success=%d msg='%s'",
                    r->success, r->message.c_str());
      });
  land_called_ = true;
  RCLCPP_INFO(this->get_logger(), "LANDING — land service called");
}
```

Also update `publish_reference()` so that once we are in LANDING we
stop emitting references (`uav_manager/land` takes over through the
`LandoffTracker`):

```cpp
void publish_reference()
{
  if (!altitude_) return;
  if (phase_ == Phase::LANDING) return;   // hand off to LandoffTracker

  // ... rest unchanged
}
```

`CMakeLists.txt`:

```cmake
find_package(std_srvs REQUIRED)
ament_target_dependencies(landing_node
  rclcpp nav_msgs tf2_ros geometry_msgs mrs_msgs std_srvs)
```

Rebuild, run, take off, fly once over the tag. Expected:

```
[landing_node]: SEARCHING -> APPROACHING, target (3.00, 0.00)
[landing_node]: APPROACHING — horizontal distance 2.92 m
[landing_node]: APPROACHING — horizontal distance 0.41 m
[landing_node]: APPROACHING -> LANDING (distance 0.25 m)
[landing_node]: LANDING — land service called
[uav_manager]: land has been called
[control_manager]: switching to tracker 'LandoffTracker'
[control_manager]: descending
[landing_node]: land service: success=1 msg='landing'
[uav_manager]: land finished successfully
```

The drone touches down on the tag. The demo is complete.

## The consolidated node

The full `src/landing_node.cpp`, in one place:

```cpp
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <mrs_msgs/msg/reference_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

using namespace std::chrono_literals;
using mrs_msgs::msg::ReferenceStamped;

class LandingNode : public rclcpp::Node
{
public:
  LandingNode() : Node("landing_node")
  {
    tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/uav1/estimation_manager/odom_main", 10,
        [this](nav_msgs::msg::Odometry::SharedPtr m) {
          drone_x_  = m->pose.pose.position.x;
          drone_y_  = m->pose.pose.position.y;
          altitude_ = m->pose.pose.position.z;
        });

    pub_ref_ = this->create_publisher<ReferenceStamped>(
        "/uav1/control_manager/reference", 10);

    land_client_ = this->create_client<std_srvs::srv::Trigger>(
        "/uav1/uav_manager/land");

    pub_timer_  = this->create_wall_timer(
        50ms,  [this]() { this->publish_reference(); });
    tick_timer_ = this->create_wall_timer(
        500ms, [this]() { this->tick(); });

    RCLCPP_INFO(this->get_logger(), "landing_node started");
  }

private:
  enum class Phase { SEARCHING, APPROACHING, LANDING };

  static constexpr double APPROACH_ALT   = 1.5;
  static constexpr double ARRIVAL_RADIUS = 0.3;

  std::optional<std::pair<double,double>> look_up_tag()
  {
    try {
      auto t = tf_buffer_->lookupTransform(
          "uav1/gps_origin", "apriltag_36h11_id0",
          tf2::TimePointZero);
      if (this->now() - rclcpp::Time(t.header.stamp) >
          rclcpp::Duration(1, 0))
        return std::nullopt;
      return std::make_pair(
          t.transform.translation.x, t.transform.translation.y);
    }
    catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  void tick()
  {
    if (!altitude_) return;

    switch (phase_) {
      case Phase::SEARCHING: {
        auto tag = look_up_tag();
        if (!tag) {
          RCLCPP_INFO(this->get_logger(), "SEARCHING — no tag yet");
          return;
        }
        target_xy_ = tag;
        phase_     = Phase::APPROACHING;
        RCLCPP_INFO(this->get_logger(),
                    "SEARCHING -> APPROACHING, target (%.2f, %.2f)",
                    tag->first, tag->second);
        return;
      }
      case Phase::APPROACHING: {
        double d = std::hypot(
            *drone_x_ - target_xy_->first,
            *drone_y_ - target_xy_->second);
        if (d < ARRIVAL_RADIUS) {
          phase_ = Phase::LANDING;
          RCLCPP_INFO(this->get_logger(),
                      "APPROACHING -> LANDING (distance %.2f m)", d);
        } else {
          RCLCPP_INFO(this->get_logger(),
                      "APPROACHING — horizontal distance %.2f m", d);
        }
        return;
      }
      case Phase::LANDING: {
        if (land_called_) return;
        auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
        land_client_->async_send_request(
            req,
            [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {
              auto r = f.get();
              RCLCPP_INFO(this->get_logger(),
                          "land service: success=%d msg='%s'",
                          r->success, r->message.c_str());
            });
        land_called_ = true;
        RCLCPP_INFO(this->get_logger(), "LANDING — land service called");
        return;
      }
    }
  }

  void publish_reference()
  {
    if (!altitude_)                     return;
    if (phase_ == Phase::LANDING)       return;

    ReferenceStamped msg;
    msg.header.stamp    = this->now();
    msg.header.frame_id = "uav1/gps_origin";
    msg.reference.heading    = 0.0;
    msg.reference.position.z = APPROACH_ALT;
    if (target_xy_) {
      msg.reference.position.x = target_xy_->first;
      msg.reference.position.y = target_xy_->second;
    } else {
      msg.reference.position.x = *drone_x_;
      msg.reference.position.y = *drone_y_;
    }
    pub_ref_->publish(msg);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Publisher<ReferenceStamped>::SharedPtr           pub_ref_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr        land_client_;
  rclcpp::TimerBase::SharedPtr                             pub_timer_, tick_timer_;

  std::unique_ptr<tf2_ros::Buffer>            tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::optional<double> drone_x_, drone_y_, altitude_;
  std::optional<std::pair<double,double>> target_xy_;
  Phase phase_ = Phase::SEARCHING;
  bool  land_called_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LandingNode>());
  rclcpp::shutdown();
  return 0;
}
```

About 150 lines. Readable at a glance. Every piece corresponds
directly to a concept from the previous chapters:

- Subscription: Chapter 1–2.
- TF lookup with staleness check: Chapters 4, 12.
- Publisher to `/uav1/control_manager/reference`: Chapter 9.
- Service client: Chapters 2, 9.
- Phase-based state machine: standard practice.

## Why these design choices

### Why latch the target instead of tracking live?

Tag detection jitter at the ~1 cm scale would feed into the tracker
and manifest as slight oscillation near the ground. Latching the
target as soon as we see it once is simpler and robust enough for a
static tag. For a moving tag (follow-me), we would use a first-order
filter on live detections — out of scope.

### Why hold approach altitude, then hand off to `uav_manager/land`?

The `LandoffTracker` in MRS is tuned for touchdown. It decelerates
smoothly on the Garmin rangefinder and disarms at the ground. If we
descended manually by publishing decreasing-`z` references, we would
fight `MpcTracker`'s own smoothing and land harder.

### Why two timers?

Separating the high-rate publisher (20 Hz, for the tracker) from the
lower-rate logic (2 Hz, for state transitions) makes debugging easier
— the log is readable at 2 Hz; the tracker still gets its 20 Hz
setpoints.

### Why `std::optional`?

`std::optional<double>` encodes "I might not have this value yet"
directly in the type. The alternative is a sentinel like `NAN` or a
separate `bool have_altitude_` flag. The optional pattern is harder
to misuse.

### Why not use `wait_for_service` on the land client?

Under Zenoh, `wait_for_service` sometimes returns false even for
services that are running. We just fire the request; if the service
is not up, `async_send_request` will buffer and deliver when it
becomes available. For a one-shot land call this is fine.

## What can go wrong

### Drone approaches the tag but overshoots and wanders

`ARRIVAL_RADIUS` too small, or tracker disturbed by the constraint
profile. Raise radius to 0.5 m, or switch constraint profile to
`medium`.

### `tag in odom` keeps updating but phase never advances

Either `altitude_` is never set (odometry topic wrong) or
`target_xy_` is set but `drone_x_/drone_y_` are not. Check
subscription topic names.

### `land` service call returns `success=0`

Most common: the drone was not in `MpcTracker` mode at call time, or
the controller was switched mid-flight. Re-check the current active
tracker on the `/uav1/control_manager/diagnostics` topic.

### Drone lands beside the tag, not on it

Small XY offset, typically from the `bluefox_down → fcu` static
transform being off. Check the SDF `<pose>` for the sensor and the
static TF it produces with `tf2_echo uav1/fcu uav1/bluefox_down`. A
centimeter off in the mount becomes a centimeter off at touchdown.

### Node logs "no tag yet" forever

Either `apriltag_node` is not running, or it is subscribed to the
wrong image topic. Confirm `/detections` is publishing and the
`apriltag_36h11_id0` frame is appearing in `rqt_tf_tree`.

## Checkpoint

You can:

- Write a ~150-line C++ ROS 2 node that fuses odometry, TF, and a
  service call into an autonomous behavior.
- Explain why continuous publishing to a topic is the right pattern
  for a tracker under Zenoh.
- Handle "data not ready" gracefully with `std::optional` and early
  returns.
- Handle TF staleness explicitly rather than trusting whatever the
  buffer returns.

Chapter 14 is operations: wrapping the whole system in a tmuxinator
session so that `./start.sh` goes from nothing to a landed drone, and
a catalog of the most common failure modes across the whole stack.
