# Appendix B — Extending the Demo

Once Chapter 14's landing works, these extensions deepen the project
and exercise the concepts in ways single-shot landing does not. Each
sketch is short but self-contained.

## B.1 — Moving tag

Attach the AprilTag to a moving Gazebo model (a `ground_vehicle` with
a velocity plugin, or a simple kinematic "planar slider"). Make the
drone track and land on it.

**Changes to the world SDF.** Replace the static `<model
name="apriltag_board">` with a nested model inside a slowly-driving
`ground_vehicle`. Keep the AprilTag texture on a plate attached to the
vehicle roof.

**Changes to the landing node.** Today we latch `target_xy_` once. For
a moving tag, re-latch every tick:

```cpp
auto tag = look_up_tag();
if (tag) target_xy_ = tag;
```

…and remove the SEARCHING → APPROACHING one-way transition. The drone
now chases the tag. Keep the arrival radius generous (0.5 m) so the
drone can keep up with moderate tag motion.

**Harder version.** Extrapolate tag velocity: track the last two TF
samples, estimate `dx/dt`, and command `target_xy + v * t_forecast`.
This is a first-order feedforward controller.

## B.2 — Pre-planned trajectory with `trajectory_reference`

Replace the stepping-stone "aim at target, re-aim every tick" with a
precomputed smooth descent.

**Steps.**

1. Once `target_xy_` is latched and the drone is over the tag, compute
   a trajectory of, say, 50 points spaced 0.1 s apart, each with a
   decreasing `z` from current altitude down to 0.2 m.
2. Publish on `/uav1/control_manager/trajectory_reference` a
   `mrs_msgs/msg/TrajectoryReference` with the full point array and
   `dt = 0.1`.
3. At the last point (near ground), call `uav_manager/land` to finish.

This gives the user explicit control over the descent profile (e.g.,
slow the last 30 cm for smoother touchdown).

## B.3 — Two drones, two tags

Run two drones (`uav1`, `uav2`) each with its own AprilTag (IDs 0 and
1). They land on their own tag simultaneously.

**Changes.**

- **Spawn both drones** with different `UAV_NAME` in two separate
  panes.
- **Namespace the MRS core.** `core.launch.py` takes `UAV_NAME` as an
  argument; pass `uav1` and `uav2` respectively.
- **One `apriltag_node` per drone**, each subscribed to its drone's
  camera, configured with both tag IDs so it detects either.
- **Landing node per drone**, parameterized with `target_tag_frame`
  (e.g. `"apriltag_36h11_id0"` for `uav1`, `"..._id1"` for `uav2`).

**Watch for.** Zenoh discovery handles two full MRS stacks cleanly —
this is one of Zenoh's strengths (Chapter 10). Fast DDS in multicast
mode on a noisy Wi-Fi might struggle.

## B.4 — Failsafe behavior

What if the tag disappears mid-descent (occluded, lighting change,
detector hiccup)? Our node today would finish landing blind, which is
fine for a static tag but risky for a moving or partially occluded
one.

**Add a `tag_last_seen_`** timestamp, updated on every successful
`look_up_tag`. In `tick()`:

```cpp
auto age = this->now() - tag_last_seen_;
if (phase_ != Phase::SEARCHING && age > rclcpp::Duration(3, 0)) {
  RCLCPP_WARN(this->get_logger(), "tag lost — aborting descent, hovering");
  phase_ = Phase::SEARCHING;
  target_xy_ = std::nullopt;
  // publish_reference will now command "stay here"
}
```

Now the drone aborts on prolonged loss, hovers where it is, and
resumes the SEARCHING phase. Re-acquires if the tag returns.

## B.5 — Visual servoing instead of pose-based approach

Instead of reading tag pose and flying in world frame, use the tag
*pixel error* directly. Command the drone to move so that the tag
appears at the image center.

**Sketch.**

- Subscribe to `/detections`.
- Compute `(du, dv) = (tag_centre - (cx, cy))`.
- Publish a `reference` whose `(x, y)` is the drone's current position
  plus a small step proportional to `(du, dv)`.

This is classic image-based visual servoing (IBVS). Advantage: no
dependence on calibrated depth. Disadvantage: the math is harder when
the drone is tilted.

A good exercise for internalizing Chapter 11's camera model.

## B.6 — Use RTK instead of `gps_garmin`

Swap the estimator to `rtk` for centimeter-accuracy positioning. This
is a config change, not a code change:

```yaml
mrs_uav_managers:
  estimation_manager:
    state_estimators: ["rtk"]
    initial_state_estimator: "rtk"
```

Observe tag landing precision improve from ~20 cm (typical
`gps_garmin`) to ~3 cm. Most real outdoor MRS drones fly on RTK for
exactly this reason.

## B.7 — Swap the controller

Run `fly_reference` from Chapter 9 with `Se3Controller` vs
`MpcController`, at constraint profile `fast`. Record the drone's
position with a bag, plot in `plotjuggler`. See the overshoot
difference. Write down which feels better for each maneuver.

This is less a code exercise than a calibration one — you build
intuition for when to reach for which controller.

## B.8 — Port the landing node to Python

The whole book is C++, which is correct for production MRS. But
prototyping in Python is faster. Rewrite `landing_node.cpp` as
`landing_node.py` with `rclpy`, keeping identical behavior. Compare:

- Line count (Python typically 30–40% shorter).
- CPU usage under `ros2 topic hz`.
- TF lookup latency.

The exercise clarifies what rclcpp buys you (type safety, zero-copy,
lifecycle) and what Python costs you (GIL, higher latency).

## B.9 — Record and re-run a bag

Record every topic during a successful landing:

```bash
$ ros2 bag record -a
```

Reproduce the landing offline by replaying the bag into a world-less
run of just `apriltag_node` and `landing_node`:

```bash
$ ros2 bag play rosbag2_*
$ ros2 run apriltag_landing landing_node \
    --ros-args -p use_sim_time:=true
```

Confirm the landing decisions match the live run. This is the
foundation for automated regression testing of perception and
decision logic.

## B.10 — Add a simple behavior tree

The phase enum in `landing_node.cpp` is the world's smallest state
machine. For a longer mission (take off → fly to search pattern →
find tag → land → take off again → return home), graduate to a
proper behavior tree library like `BehaviorTree.CPP`.

This is the natural next project after this book.

Each extension above is a week of evening hacking. Picking one and
finishing it is worth more than skimming all ten.
