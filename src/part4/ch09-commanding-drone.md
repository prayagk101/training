# Chapter 9 — Commanding the Drone

## Goal

Fly the drone from C++ code. Three ways: `goto` service, `reference`
topic, and trajectory. Understand when to pick each.

## What you will understand by the end

- `MpcTracker` vs `LandoffTracker` — when each is active.
- `MpcController` vs `Se3Controller` — what each optimizes for.
- Constraint profiles and their effect on achievable velocity.
- The three commanding interfaces: `goto`, `reference` (topic),
  `trajectory_reference`.
- Why the `reference` topic is more robust than the `goto` service
  for continuous tracking.

## Theory

### Tracker or controller?

- **Tracker** = trajectory generator. Takes a goal state (one waypoint,
  a trajectory, a velocity) and emits a smooth reference state
  (position, velocity, acceleration, heading) at every control tick.
- **Controller** = error-to-actuation mapper. Takes (reference, current)
  and emits (thrust, attitude) for the flight controller.

Both are plugins of `control_manager`. They can be switched
independently at runtime.

### The trackers

- **`MpcTracker`** — solves a constrained MPC over a finite horizon
  every tick. Handles reference changes gracefully: if you issue a new
  `goto` while it is flying to an old one, it replans the trajectory.
  Default for general flight.
- **`LandoffTracker`** — dedicated to takeoff and landing. Executes a
  predefined vertical profile. Activated automatically by
  `uav_manager` during takeoff/land and then handed back to
  `MpcTracker`.
- **`LineTracker`** — straight-line trajectories, simpler than MPC.
- **Null tracker** — emits no reference. The drone coasts (or falls)
  until someone issues a command.

### The controllers

- **`MpcController`** — MPC in the control loop. Smoother tracking,
  better damping of oscillations, more tolerant of coarse references.
  Use this as a default.
- **`Se3Controller`** — SE(3) geometric controller. Lower latency,
  sharper tracking, less damping. Popular for aggressive maneuvers.

For the landing demo, MpcController is the right choice; Se3 tends to
oscillate on `gps_garmin` altitude.

### Constraint profiles

Located in `$MRS_SIM/config/constraints.yaml`. Three standard profiles:

| Profile  | Max horiz vel | Max horiz acc | Max tilt |
|----------|---------------|---------------|----------|
| `slow`   | 1.0 m/s       | 1.0 m/s²      | 15°      |
| `medium` | 4.0 m/s       | 3.0 m/s²      | 25°      |
| `fast`   | 8.0 m/s       | 5.0 m/s²      | 35°      |

Default on `gps_garmin`: `slow`. Switch with:

```bash
$ ros2 service call /uav1/constraint_manager/set_constraints \
    mrs_msgs/srv/String "{value: 'medium'}"
```

### Three commanding interfaces

#### `goto` (service)

One-shot: send a waypoint, the tracker plans a trajectory to it,
executes. New `goto` during flight → replan to the new point.

Type: `mrs_msgs/srv/ReferenceSrv`.

Use for: simple "go there". Under Zenoh, prefer the topic variant
(see below).

#### `reference` (topic)

Continuous: publish a `ReferenceStamped` message. Each message is
treated as the current target. Publish at any rate the tracker can
absorb (20–50 Hz is typical).

Topic: `/uav1/control_manager/reference`.
Type: `mrs_msgs/msg/ReferenceStamped`.

Use for: visual servoing, continuously updating targets, anything
where the goal changes faster than a service round-trip.

#### `trajectory_reference` (topic)

Full trajectory: publish a `TrajectoryReference` containing a series
of points at fixed dt. The tracker follows them exactly.

Topic: `/uav1/control_manager/trajectory_reference`.

Use for: pre-planned paths, splines, formations.

## What we are building

Three C++ executables in `apriltag_landing`:

1. **`fly_goto`** — calls `goto` to visit four waypoints of a 2 m
   square, waits between.
2. **`fly_reference`** — publishes `reference` continuously, cycling
   through the same square every 20 s.
3. **`fly_trajectory`** — publishes a 5 s figure-eight trajectory.

Only `fly_reference` will be kept in the package long-term; the
others are here for understanding.

## Do this — Step 1: Add dependencies

In `package.xml`:

```xml
<depend>mrs_msgs</depend>
<depend>std_srvs</depend>
```

In `CMakeLists.txt`:

```cmake
find_package(mrs_msgs REQUIRED)
find_package(std_srvs REQUIRED)
```

## Do this — Step 2: Write `fly_reference`

Create `src/fly_reference.cpp`:

```cpp
#include <chrono>
#include <cmath>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <mrs_msgs/msg/reference_stamped.hpp>

using namespace std::chrono_literals;
using mrs_msgs::msg::ReferenceStamped;

class FlyReference : public rclcpp::Node
{
public:
  FlyReference() : Node("fly_reference")
  {
    pub_ = this->create_publisher<ReferenceStamped>(
        "/uav1/control_manager/reference", 10);
    start_time_ = this->now();
    timer_ = this->create_wall_timer(
        50ms, [this]() { this->publish_setpoint(); });
    RCLCPP_INFO(this->get_logger(), "fly_reference started");
  }

private:
  void publish_setpoint()
  {
    double t = (this->now() - start_time_).seconds();

    // Square corners at 2m radius, one corner every 5 seconds.
    const double R = 2.0;
    int corner = static_cast<int>(t / 5.0) % 4;
    double x = 0, y = 0;
    switch (corner) {
      case 0: x =  R; y =  R; break;
      case 1: x = -R; y =  R; break;
      case 2: x = -R; y = -R; break;
      case 3: x =  R; y = -R; break;
    }

    ReferenceStamped msg;
    msg.header.stamp    = this->now();
    msg.header.frame_id = "uav1/gps_origin";
    msg.reference.position.x = x;
    msg.reference.position.y = y;
    msg.reference.position.z = 2.0;
    msg.reference.heading    = 0.0;
    pub_->publish(msg);
  }

  rclcpp::Publisher<ReferenceStamped>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time start_time_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FlyReference>());
  rclcpp::shutdown();
  return 0;
}
```

Things to notice:

- **`header.frame_id = "uav1/gps_origin"`** — the reference is in the
  odometry frame, not in `world`. The tracker applies it directly.
- **Publishing at 20 Hz** (`50ms`). MpcTracker absorbs this rate
  cleanly; going much higher (200 Hz+) is wasteful but not harmful.
- **Same target repeated** for 5 s, then jumps. The tracker handles
  both the "stay here" and "replan to new point" cases.

Add to `CMakeLists.txt`:

```cmake
add_executable(fly_reference src/fly_reference.cpp)
ament_target_dependencies(fly_reference rclcpp mrs_msgs)
target_link_libraries(fly_reference "${cpp_typesupport_target}")

install(TARGETS fly_reference DESTINATION lib/${PROJECT_NAME})
```

## Do this — Step 3: Try it

With the MRS stack already running and drone hovering after takeoff:

```bash
$ colcon build --packages-select apriltag_landing
$ source install/setup.bash
$ ros2 run apriltag_landing fly_reference
```

Expected: the drone flies a 2×2 m square, pausing 5 s at each corner,
continuously.

In another terminal, check the rate:

```bash
$ ros2 topic hz /uav1/control_manager/reference
average rate: 20.000
```

## Do this — Step 4: The goto service variant

Create `src/fly_goto.cpp`:

```cpp
#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <mrs_msgs/srv/reference_srv.hpp>

using mrs_msgs::srv::ReferenceSrv;

class FlyGoto : public rclcpp::Node
{
public:
  FlyGoto() : Node("fly_goto")
  {
    client_ = this->create_client<ReferenceSrv>(
        "/uav1/control_manager/goto");

    // Do not wait_for_service — under Zenoh it lies. Just call.
    waypoints_ = {{2, 2, 2}, {-2, 2, 2}, {-2, -2, 2}, {2, -2, 2}};

    timer_ = this->create_wall_timer(
        std::chrono::seconds(8),
        [this]() { this->send_next(); });
  }

private:
  void send_next()
  {
    auto req = std::make_shared<ReferenceSrv::Request>();
    auto wp  = waypoints_[idx_ % waypoints_.size()];
    req->reference.position.x = wp[0];
    req->reference.position.y = wp[1];
    req->reference.position.z = wp[2];
    req->reference.heading    = 0.0;

    auto future = client_->async_send_request(
        req,
        [this, wp](rclcpp::Client<ReferenceSrv>::SharedFuture response) {
          auto r = response.get();
          RCLCPP_INFO(this->get_logger(),
                      "goto (%.1f, %.1f, %.1f): success=%d msg='%s'",
                      wp[0], wp[1], wp[2], r->success, r->message.c_str());
        });

    RCLCPP_INFO(this->get_logger(),
                "goto (%.1f, %.1f, %.1f) sent", wp[0], wp[1], wp[2]);
    idx_++;
  }

  rclcpp::Client<ReferenceSrv>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<std::array<double,3>> waypoints_;
  int idx_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FlyGoto>());
  rclcpp::shutdown();
  return 0;
}
```

Compile and run. Under Fast DDS this works fine. Under Zenoh, the
`async_send_request` completes but the response never arrives (or
arrives much later), and you get no "success=1" log line for minutes.
The drone, meanwhile, may or may not fly.

This asymmetry is exactly why Chapter 10 exists. For now, use
`fly_reference` as your commanding interface.

## Do this — Step 5: Switch controllers at runtime

With the drone hovering:

```bash
$ ros2 service call /uav1/control_manager/switch_controller \
    mrs_msgs/srv/String "{value: 'Se3Controller'}"
```

In the `control_manager` logs:

```
[control_manager]: switching from 'MpcController' to 'Se3Controller'
[control_manager]: controller 'Se3Controller' active
```

The drone visibly responds sharper (and on `gps_garmin` may oscillate
slightly). Switch back:

```bash
$ ros2 service call /uav1/control_manager/switch_controller \
    mrs_msgs/srv/String "{value: 'MpcController'}"
```

## Do this — Step 6: Switch constraint profiles

```bash
$ ros2 service call /uav1/constraint_manager/set_constraints \
    mrs_msgs/srv/String "{value: 'medium'}"
```

Relaunch `fly_reference` — the square is traversed much faster. The
5 s dwell at each corner stays, but the transits between corners are
noticeably quicker.

> **Pitfall** — Constraints are a safety limit on what the tracker can
> ask of the controller. Switching to `fast` does not guarantee the
> drone flies fast; it allows it. The tracker still respects the
> trajectory generation horizon.

## What can go wrong

### `fly_reference` publishes but the drone stays still

Two common causes:

1. You are not in `MpcTracker`. After takeoff, `uav_manager` switches
   from `LandoffTracker` back to `MpcTracker` automatically — check
   `ros2 topic echo /uav1/control_manager/diagnostics --once`. If
   `active_tracker` is not `MpcTracker`, switch explicitly.
2. `frame_id` is wrong. The reference frame must be a frame TF knows
   about. `uav1/gps_origin` is correct for `gps_garmin`. On a different
   estimator the name differs (`uav1/rtk_origin`, etc.).

### `goto` completes but MPC keeps replanning and the drone crawls

You are calling `goto` too frequently. Each call resets the trajectory.
Rate-limit to one call per 2-3 seconds, or (better) switch to the
reference topic.

### Commands work but drone oscillates at low altitudes

`Se3Controller` on `gps_garmin` close to the ground. Switch to
`MpcController` or take off higher.

### `switch_controller` returns `not found`

Controller name mismatch. List available:

```bash
$ ros2 topic echo /uav1/control_manager/diagnostics --once | grep available
```

## Checkpoint

You can:

- Pick the right commanding interface for the job (`goto`,
  `reference`, `trajectory`).
- Switch trackers, controllers, and constraint profiles at runtime.
- Write a C++ node that publishes a `ReferenceStamped` stream and
  make the drone follow it.

Chapter 10 addresses the elephant in the room: why did `ros2 service
call /goto` hang in Chapter 8, and why did `fly_goto` in this chapter
not print its success line under Zenoh?
