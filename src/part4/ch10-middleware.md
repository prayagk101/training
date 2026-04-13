# Chapter 10 — The Middleware Layer

## Goal

Understand RMW: what it is, why `rmw_zenoh_cpp` exists, and the
concrete rules for writing nodes that work under it. By the end you
can explain why `ros2 service call` sometimes hangs, why Chapter 9's
`fly_goto` was fragile, and why `fly_reference` worked.

## What you will understand by the end

- What RMW is and where it sits in the stack.
- The three ROS 2 RMW options: Fast DDS, Cyclone DDS, Zenoh.
- Zenoh's architecture: peer-to-peer with an optional router.
- The Zenoh services problem and its symptoms.
- Practical rules: topics over services for time-critical work.
- How to decide which RMW to use for a new project.

## Theory

### The stack

```
 your_node.cpp
      |
      v
  +---------+
  | rclcpp  |     C++ client library — API you use.
  +---------+
      |
      v
  +---------+
  |  rmw    |     Abstract interface (ROS middleware abstraction).
  +---------+
      |
      v
  +---------------------+
  | rmw_fastrtps_cpp    |  One of several RMW implementations.
  | or rmw_cyclonedds   |
  | or rmw_zenoh_cpp    |
  +---------------------+
      |
      v
  +---------------------+
  | DDS / Zenoh         |  The actual network protocol.
  +---------------------+
```

**RMW** stands for "ROS middleware". It is the C-level interface that
every wire-format plugin must implement: "create a publisher", "create
a subscription", "discover peers", "deliver a message". `rclcpp` calls
RMW; RMW calls the plugin; the plugin talks the protocol.

You pick a plugin with an environment variable:

```bash
$ export RMW_IMPLEMENTATION=rmw_zenoh_cpp
```

Every ROS 2 executable launched in that shell uses Zenoh. No source
code changes.

### The three plugins

- **Fast DDS (`rmw_fastrtps_cpp`)**. The default in most ROS 2
  distributions. Standard DDS protocol. Discovery is multicast: every
  node broadcasts its existence to everyone on the network.
  Scales poorly past ~50 nodes; broadcasts saturate small networks.
- **Cyclone DDS (`rmw_cyclonedds_cpp`)**. Different DDS vendor, same
  discovery model. Slightly better scaling, slightly different bugs.
- **Zenoh (`rmw_zenoh_cpp`)**. Not DDS. Different protocol with a
  different discovery model — peer-to-peer with an optional **router**
  process. Much better scaling; cleaner behavior across network
  boundaries (e.g., drone-to-ground-station over Wi-Fi). Used by MRS
  for anything involving more than one machine.

### How Zenoh discovery works

In Zenoh every node is a **peer**. Peers discover each other two ways:

1. Locally via gossip-style broadcast.
2. Through a **router** — a long-running process (`rmw_zenohd`) that
   every peer connects to. The router maintains the directory; peers
   ask the router "who publishes topic X?".

MRS launches start `rmw_zenohd` as their first pane. If it is not
running, discovery works only between peers on the same host and can
be slow or inconsistent across networks.

### The services problem

Zenoh implements ROS 2 topics cleanly — pub/sub is Zenoh's natural
model. It implements ROS 2 services less cleanly: they are modeled as
queryable resources, and the discovery path for finding a service
client ↔ service server pair does not always converge.

Symptoms:

- `ros2 service call` prints `waiting for service to become available`
  and never returns, even though `ros2 service list` shows the service
  and the server is running.
- `rclcpp::Client::wait_for_service()` returns `false` — the client
  thinks the service is not there, but it is.
- `async_send_request` fires but the response future never completes.

Causes: the Zenoh side has not routed the request, or the response is
routed to a Zenoh resource the client is not listening on.

In practice, services *sometimes* work under Zenoh. You will call the
takeoff service and it succeeds. Then later you call the goto service
and it hangs. Root-causing each failure is rarely worth the time;
sidestep by using topics.

### The practical rule

**Under Zenoh, publish to a topic for anything time-critical. Reserve
services for one-shot startup actions, and tolerate occasional hangs
on those.**

Concretely:

| Task                | Interface          | Why                              |
|---------------------|--------------------|----------------------------------|
| Take off            | service            | one-shot; retry by hand if hang  |
| Fly to a waypoint   | reference topic    | continuous; no services involved |
| Visual servoing     | reference topic    | idem                             |
| Land                | service            | one-shot; retry                  |
| Switch controller   | service            | one-shot                         |
| Configure at launch | parameters (YAML)  | no runtime services              |

This is why Chapter 9's `fly_reference` works and `fly_goto` is
fragile.

## What we are building

Nothing new in code. Two experiments to confirm the theory, and one
refactor: the `landing_trigger` service from Chapter 2 stays as a
*service*, because it fires once at the user's command and we are
willing to retry on failure. The landing node (Chapter 13) will use
the `reference` topic to publish continuous setpoints during descent,
and only call the `uav_manager/land` service at the final touchdown.

## Do this — Step 1: See it fail under Zenoh

Terminal 1:

```bash
$ ros2 run rmw_zenoh_cpp rmw_zenohd
```

Terminal 2:

```bash
$ export RMW_IMPLEMENTATION=rmw_zenoh_cpp
$ ros2 run apriltag_landing landing_trigger
```

Terminal 3:

```bash
$ export RMW_IMPLEMENTATION=rmw_zenoh_cpp
$ ros2 service list | grep start_landing
/uav1/start_landing

$ ros2 service call /uav1/start_landing apriltag_landing/srv/StartLanding
waiting for service to become available...
```

The call hangs. Eventually you Ctrl-C it.

## Do this — Step 2: See it work under Fast DDS

In Terminal 2, kill the trigger. `unset RMW_IMPLEMENTATION`. Relaunch:

```bash
$ unset RMW_IMPLEMENTATION
$ ros2 run apriltag_landing landing_trigger
```

Terminal 3:

```bash
$ unset RMW_IMPLEMENTATION
$ ros2 service call /uav1/start_landing apriltag_landing/srv/StartLanding
```

Expected: an immediate response.

The only difference between the two runs is the RMW. Same code, same
network.

## Do this — Step 3: See that topics work fine under Zenoh

In Terminal 2:

```bash
$ export RMW_IMPLEMENTATION=rmw_zenoh_cpp
$ ros2 run apriltag_landing status_publisher
```

Terminal 3:

```bash
$ export RMW_IMPLEMENTATION=rmw_zenoh_cpp
$ ros2 topic hz /uav1/status
average rate: 1.000
```

Works. Topics are Zenoh's strength.

## Do this — Step 4: The cache effect

Sometimes a Zenoh service works on the *second* call after the first
warms the route. Try:

```bash
$ ros2 service call /uav1/start_landing apriltag_landing/srv/StartLanding &
<wait 5 seconds, Ctrl-C>
$ ros2 service call /uav1/start_landing apriltag_landing/srv/StartLanding
```

You may get an immediate response on the second try. This is why
occasional hangs are not deterministic: Zenoh's routing state is
stateful, and warming the route can make subsequent calls succeed.
Frustrating but real.

## Do this — Step 5: Inspect the router

```bash
$ curl -s localhost:8000/@/router/local
```

(The router exposes a REST admin interface if built with the `plugins_rest_api`
feature.) Expected: JSON describing known peers, subscribed resources, and
active sessions. You rarely need this, but it is the source of truth when
discovery misbehaves.

## When to pick which RMW

Rules of thumb:

- **Single machine, desktop demo**. Fast DDS. Simplest, works
  out-of-the-box, no router to manage.
- **Multi-machine, multi-robot, real deployment**. Zenoh. The gains
  (scaling, cleaner cross-network behavior, easier firewall rules)
  outweigh the services friction.
- **Mixed fleet**. Pick one and commit. RMWs do not interop.

For this book, MRS dictates: Zenoh. The rest of the book assumes it.

## What can go wrong

### "Services hang but I am on Fast DDS"

Different problem. Usually a `ROS_DOMAIN_ID` mismatch, or the server
is not actually running. Zenoh's hang is distinctive — it says
"waiting for service to become available" *even though* `service list`
sees the service.

### Nodes on two different machines do not see each other

Under Zenoh: the router is not reachable. Make sure both machines can
reach `rmw_zenohd`'s port (default 7447) and that exactly one router
is running on the LAN. More than one router is supported but rarely
what you want.

Under DDS: a firewall is blocking multicast. DDS discovery uses UDP
multicast by default.

### Message rate is much lower under Zenoh than under DDS

Usually fine for typical rates (30–100 Hz). For very high-rate topics
(e.g., >500 Hz IMU), tune Zenoh's congestion control. This is an
advanced topic not covered here.

### A node works on its author's laptop but hangs on mine

Authors often leave `RMW_IMPLEMENTATION` unset, defaulting to Fast DDS.
Read their launch files — if they do not export the RMW explicitly,
they have been testing only on DDS, and their service calls will hang
for you under Zenoh.

## Checkpoint

You can:

- Explain what RMW is and where the plugin slots in.
- Identify a Zenoh service hang by its signature.
- Choose the appropriate commanding interface for a given RMW.
- Run and diagnose `rmw_zenohd`.

In Chapter 11 we leave middleware behind for the rest of the book and
return to the actual mission: turning camera pixels into metric
coordinates, so the landing node can know where the tag is.
