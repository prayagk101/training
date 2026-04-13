# Appendix C — Reading MRS Source Code

A guided tour of where key behaviors live in the MRS codebase, so you
can start contributing upstream — or just answer "but *why* does it
do that?" without asking the maintainers.

## The repositories that matter

Cloned into `~/git/` during MRS installation:

- **`mrs_uav_managers`** — the four managers from Chapter 8. The
  `control_manager`, `uav_manager`, `estimation_manager`, and
  `constraint_manager` nodes and their plugin infrastructure.
- **`mrs_uav_trackers`** — `MpcTracker`, `LandoffTracker`,
  `LineTracker`, `SpeedTracker`. Each tracker is a plugin loaded by
  `control_manager` at runtime.
- **`mrs_uav_controllers`** — `MpcController`, `Se3Controller`,
  `MidairActivationController`, `FailsafeController`. Plugins loaded
  alongside trackers.
- **`mrs_uav_estimators`** — `Gps`, `GpsGarmin`, `Rtk`, `Vio`, ...
  Plugins of `estimation_manager`.
- **`mrs_uav_gazebo_simulator`** — this repository. Launch files,
  world definitions, `mrs_drone_spawner`.
- **`mrs_uav_hw_api`** + **`mrs_uav_px4_api`** — the interfaces to the
  flight controller. `hw_api` is abstract, `px4_api` is its PX4
  implementation.
- **`mrs_msgs`** — every message and service you `#include`.
- **`mrs_lib`** — common C++ utilities: `ParamLoader`,
  `Transformer`, `AttitudeConverter`, `ProfilerRoutine`. Used
  everywhere.

## How to navigate a new MRS repository

A predictable structure:

```
mrs_uav_something/
├── CMakeLists.txt
├── package.xml
├── README.md                # start here
├── launch/                  # entry points
│   └── something.launch.py
├── config/                  # YAML defaults
│   └── default.yaml
├── src/                     # C++ sources
│   └── something.cpp
├── include/                 # public headers
│   └── mrs_uav_something/
│       └── something.h
├── plugins/                 # loadable plugin descriptors
│   └── plugins.xml
└── scripts/                 # helper bash, Python
```

**Step 1 — launch file.** Identifies nodes and their parameter
loading order.

**Step 2 — config YAML.** Default values; understand what the node
expects configured.

**Step 3 — source.** Start at `main()` or the node class constructor.
MRS nodes all follow the same template.

**Step 4 — plugin descriptors.** For `pluginlib`-based plugins
(trackers, controllers, estimators), `plugins.xml` lists the classes
and their `type="..."` names.

## Worked example — what happens when a user calls `takeoff`

End-to-end trace of:

```bash
$ ros2 service call /uav1/uav_manager/takeoff std_srvs/srv/Trigger
```

### Step 1 — the service handler in `uav_manager`

In `mrs_uav_managers/src/uav_manager.cpp`, the node advertises:

```cpp
srv_takeoff_ = nh.advertiseService("takeoff_in",
                                   &UavManager::callbackTakeoff, this);
```

`callbackTakeoff` runs in the ROS executor thread. It:

1. Checks preconditions (armed? offboard? not already flying?).
2. Calls `control_manager/switch_tracker` to activate
   `LandoffTracker`.
3. Computes a target pose (current XY, altitude from parameter
   `takeoff_height`).
4. Calls `control_manager/goto` with the target.
5. Returns the service response immediately.

The actual ascent is asynchronous — `uav_manager` fires and forgets,
and monitors completion via feedback from `LandoffTracker`.

### Step 2 — tracker switch in `control_manager`

`mrs_uav_managers/src/control_manager.cpp` receives the
`switch_tracker` request. It:

1. Calls `deactivate()` on the current tracker (usually
   `NullTracker`).
2. Loads `LandoffTracker` via `pluginlib::ClassLoader` if not already
   loaded.
3. Calls `activate()` on it with the current state as initial
   condition.

### Step 3 — the tracker generates the trajectory

`mrs_uav_trackers/src/landoff_tracker.cpp` emits a reference state
every tick (200 Hz) via its `update()` method. For takeoff:

1. Hold current XY.
2. Ramp altitude from current to target over ~3 s, respecting the
   constraint profile's `max_z_velocity` and `max_z_acceleration`.
3. Signal `tracker_status.have_goal = true` until altitude reached,
   then `have_goal = false`.

### Step 4 — the controller follows

`control_manager` passes (reference, current_state) to the active
controller. `mrs_uav_controllers/src/mpc_controller.cpp`:

1. Builds a QP problem with reference/state diff and constraints.
2. Solves for thrust + attitude.
3. Returns a `ControlCommand` to `control_manager`.

### Step 5 — `control_manager` forwards to `hw_api`

`control_manager` publishes the command on the `hw_api` input topics
(attitude setpoint, actuator command, etc. — depending on which
mode `hw_api` is in).

### Step 6 — `mrs_uav_px4_api` translates

`mrs_uav_px4_api/src/api.cpp` converts the generic `ControlCommand`
into PX4-specific `mavros` or `microxrcedds`-ish messages, published
to the PX4 SITL or real drone.

### Step 7 — feedback up the chain

PX4 reports altitude → `mavros/uxrcedds` → `hw_api` → odometry →
`estimation_manager` → `control_manager` → current state to tracker.
When the tracker sees altitude = target, it clears `have_goal`.

### Step 8 — `uav_manager` notices

`uav_manager` subscribes to `control_manager/diagnostics`. When it
sees `tracker_status.have_goal = false` while `active_tracker ==
LandoffTracker` and altitude = target:

1. Log `takeoff finished successfully`.
2. Call `control_manager/switch_tracker` to `MpcTracker`.
3. Update internal state to "flying".

Takeoff complete.

**Total time, from service call to hover.** ~3 s.

**Number of files touched conceptually.** 8 sources across 5
repositories.

**How many lines of actual user code?** One service call.

That mismatch is why the MRS stack feels magical — and why reading
the source occasionally is the only way to really understand it.

## Fast-grep recipes

When chasing something, these searches usually find the answer in
one shot:

```bash
# Who publishes this topic?
$ grep -rn "advertise.*my_topic_name" ~/git/mrs_*

# Where is this service defined?
$ grep -rn "advertiseService.*takeoff" ~/git/mrs_*

# Where is this parameter loaded?
$ grep -rn "loadParam.*takeoff_height" ~/git/mrs_*

# Who calls this function?
$ grep -rn "setTrackerOutput" ~/git/mrs_*

# All tracker plugin registrations
$ find ~/git/mrs_* -name plugins.xml -exec cat {} \;
```

## Contributing back

MRS welcomes pull requests. Their process:

1. Fork the repo on GitHub.
2. Develop on a branch; match the project's C++ style (they run
   `clang-format`, check `.clang-format` in each repo).
3. Open a PR against `main`. Explain *why* — they will ask.
4. Iterate with reviewers. Expect comments on naming,
   ParamLoader usage, and log level choices.

The `mrs_lib::ParamLoader` idiom is the single biggest stylistic
expectation — use it for every parameter you read. Skimming
`mrs_lib/include/mrs_lib/param_loader.h` once is worth an hour later.

## Beyond the source

- **MRS wiki** — `ctu-mrs.github.io`. High-level docs, often the
  fastest lookup for service names, config keys.
- **Their papers** — the MPC tracker and controller are published.
  Read them when the implementation stops making sense.
- **Issue tracker** — every repo has one. Real users' real bugs, often
  with working-around-it recipes in the comments.

You do not need to read every line of every repo. You need to know
where to look when something surprises you, and the roadmap above
should make that possible.

## Closing

You have now:

- Taken a student with ROS 2 installed and a vague sense of what
  "middleware" means, and turned them into a contributor who can read
  the MRS stack, spawn a drone with sensors, command it from C++,
  localize an AprilTag in world frame, and autonomously land on it.
- Built a complete demo in under 1,500 lines of original C++, none of
  it throwaway.
- Seen enough of the MRS stack's architecture to reason about which
  manager owns which behavior.

That is genuinely all the foundation you need to start writing
non-trivial ROS 2 / MRS applications. Everything else is
domain-specific practice.

Welcome to the stack.
