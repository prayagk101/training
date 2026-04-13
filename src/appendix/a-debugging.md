# Appendix A — Debugging Toolbox

A reference of the tools you will reach for when something goes wrong.
For each one: what it answers, how to invoke it, the output you read
first.

## `ros2 node info <node>`

**Answers.** "What is this node actually doing?" Lists every
subscription, publisher, service, client, and parameter the node
exposes.

**Invoke.**

```bash
$ ros2 node info /uav1/control_manager
```

**Read.** Check the "Subscribers" section first — if a topic you
expected is missing, the node is not subscribed to it. Under Zenoh,
also verify every topic's *type* — a mismatched type looks like
"subscribed but no data" because RMW quietly drops the mismatch.

## `ros2 topic hz <topic>`

**Answers.** "Is this topic actually flowing, at what rate, with what
jitter?"

**Invoke.**

```bash
$ ros2 topic hz /uav1/estimation_manager/odom_main
```

**Read.** Expect the advertised rate. Large standard deviation (> 10%
of mean) suggests a busy publisher (shared thread, saturated queue)
or a flaky RMW. If it prints nothing for several seconds, either the
publisher is not running or RMW is not routing.

## `ros2 topic echo <topic> --once`

**Answers.** "What does one message actually contain?"

**Invoke.**

```bash
$ ros2 topic echo /uav1/control_manager/diagnostics --once
```

**Read.** Scan for the field you care about (`active_tracker`,
`flying_normally`, etc.) and compare to expectation. `--once` keeps
the output short; drop it for a live stream.

## `ros2 topic echo <topic> --filter "<python-expr>"`

**Answers.** "Show me only messages that meet this condition."

**Invoke.**

```bash
$ ros2 topic echo /detections --filter "len(m.detections) > 0"
```

**Read.** Useful when you want to see detections only when the tag is
in frame, not the empty messages that flood the output otherwise.

## `rqt_graph`

**Answers.** "What is connected to what?" Visual graph of nodes (as
ellipses) and topics (as rectangles).

**Invoke.**

```bash
$ ros2 run rqt_graph rqt_graph
```

**Read.** Look for missing edges. If the landing node is not
receiving odometry, there is no arrow from `odom_main` to
`landing_node`. Turn off "Dead sinks" and "Leaf topics" filters to
see the raw graph.

## `ros2 run tf2_tools view_frames`

**Answers.** "What does the TF tree look like?"

**Invoke.**

```bash
$ ros2 run tf2_tools view_frames
$ xdg-open frames.pdf
```

**Read.** Every broadcasting node should appear as a parent of its
frame. Disconnected frames (drifting in space) mean a static
publisher is missing. "Most recent" timestamps at the top show
freshness — a stale frame indicates a node crashed silently.

## `ros2 run tf2_ros tf2_echo <parent> <child>`

**Answers.** "What is the transform between these two frames right
now?"

**Invoke.**

```bash
$ ros2 run tf2_ros tf2_echo uav1/gps_origin uav1/fcu
```

**Read.** Translation and quaternion, updated as TF changes. If the
shell prints "Waiting for transform" forever, the chain is broken:
use `view_frames` to find the gap.

## `ros2 bag record` / `play`

**Answers.** "Can I reproduce this bug offline?"

**Invoke.**

```bash
$ ros2 bag record /uav1/bluefox_down/image_raw \
                  /uav1/bluefox_down/camera_info \
                  /uav1/estimation_manager/odom_main \
                  /tf /tf_static
...  (crash happens)
$ ros2 bag play rosbag2_2026_04_12-10_30_00
```

**Read.** On playback, start your node of interest with
`use_sim_time: true`. The bag republishes `/clock` as it had it, so
TF, timers, and rates match the original run.

## `plotjuggler`

**Answers.** "How is this numeric value changing over time?" The best
tool for oscillations, drifts, slow leaks.

**Invoke.**

```bash
$ sudo apt install ros-jazzy-plotjuggler-ros
$ ros2 run plotjuggler plotjuggler
```

Drag topics from the left panel to the plot area. For a bag,
File → Open Data → pick the bag.

**Read.** Position Z vs. time during descent. A staircase rather
than a smooth ramp? The tracker is being reset. Non-zero slope when
hovering? Odometry drift.

## `rqt_plot`

**Answers.** Same as plotjuggler but simpler. Good for a quick look.

**Invoke.**

```bash
$ ros2 run rqt_plot rqt_plot /uav1/estimation_manager/odom_main/pose/pose/position/z
```

**Read.** Scrolling time-series; hard to pan/zoom compared to
plotjuggler, but instant.

## `rqt_image_view`

**Answers.** "What is the camera seeing?"

**Invoke.**

```bash
$ ros2 run rqt_image_view rqt_image_view
```

Pick the topic from the dropdown.

**Read.** Confirm the tag is visible, sharp, and well-lit. Image too
dark? Check Gazebo lighting. Image blurry? Camera motion blur
settings.

## `gdb` on a ROS 2 node

**Answers.** "Where did my C++ node segfault?"

**Invoke** (`CMakeLists.txt`):

```cmake
set(CMAKE_BUILD_TYPE Debug)
```

Then launch the node under GDB directly rather than via `ros2 run`:

```bash
$ gdb --args ./install/apriltag_landing/lib/apriltag_landing/landing_node \
  --ros-args -p use_sim_time:=true
(gdb) run
...
Program received signal SIGSEGV
(gdb) bt
```

**Read.** The stack trace. Look for the deepest frame in your own
code, not in rclcpp.

## `RCLCPP_DEBUG` + `--ros-args --log-level <node>:=DEBUG`

**Answers.** "What is my own node thinking?" without rebuilding.

**Invoke.**

```cpp
RCLCPP_DEBUG(this->get_logger(), "tag age %.3f s", age);
```

At run-time:

```bash
$ ros2 run apriltag_landing landing_node \
  --ros-args --log-level landing_node:=DEBUG
```

**Read.** Debug lines appear without recompiling. Cheap introspection
for timer callbacks and lookup failures.

## Reading MRS's own logs

Under tmux, every MRS pane is already a log. When something in the
stack misbehaves, `Ctrl-b` and cycle through panes. The pane with a
red error is usually the culprit — but also scroll back one screen on
the pane *before* it (dependency order) for upstream causes.

## Zenoh router admin

**Answers.** "Does the router know about this topic?"

**Invoke.**

```bash
$ curl -s localhost:8000/@/router/local | jq
```

(Requires Zenoh built with REST admin.) The JSON lists sessions and
subscribed resources. If a topic you expect is missing here, the
client never registered with the router.

## Priorities

1. `topic hz` — is anything flowing?
2. `node info` — am I connected to what I think I am?
3. `tf2_echo` — is the geometry what I think it is?
4. `plotjuggler` — is the shape of the signal what I think it is?

Ninety percent of mysterious failures resolve in that order.
