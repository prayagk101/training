# Chapter 3 — Packages and Launch Files

## Goal

By the end of this chapter you stop typing `ros2 run ...` in four
terminals. A single `ros2 launch apriltag_landing bringup.launch.py`
starts the publisher, the listener, and the landing trigger with
parameters loaded from YAML and the publish rate overridable on the
command line.

## What you will understand by the end

- The package layout conventions MRS (and most serious projects) use.
- Why launch files in ROS 2 are Python programs, not XML.
- How to load parameters from YAML, pass them from the command line,
  and remap topic names.
- How to include one launch file from another.

## Theory

A **launch file** is a Python program that describes a set of
processes to start and how they connect. It is not declarative — it is
code, which means you can use loops, conditionals, and path
substitutions. The downside is that you must understand a handful of
`launch` and `launch_ros` classes to read any example.

The three classes you will use constantly:

- **`Node`** (from `launch_ros.actions`) — declares a single process
  that is a ROS 2 node. You give it a package name, executable name,
  optional name override, parameter file, and remappings.
- **`DeclareLaunchArgument`** — declares a command-line argument for
  the launch file itself, with a default value and a help string.
  Callers can override with `key:=value`.
- **`LaunchConfiguration(name)`** — a lazy reference to the value of a
  launch argument. Used inside `Node`, the value is substituted at
  launch time. Do not try to read it with Python `str()` — it is a
  substitution, not a string.

## What we are building

- A `config/bringup.yaml` with initial parameters for
  `status_publisher`.
- A `launch/bringup.launch.py` that starts all three executables with
  that parameter file.
- A command-line override so `ros2 launch ... publish_rate_hz:=10.0`
  runs the publisher at 10 Hz.

## Do this — Step 1: Add package directories

```bash
$ cd ~/ros2_book_ws/src/apriltag_landing
$ mkdir -p config launch
```

A conventional C++ ROS 2 package looks like:

```
apriltag_landing/
├── CMakeLists.txt
├── package.xml
├── include/apriltag_landing/   # public C++ headers
├── src/                        # .cpp files
├── msg/                        # message definitions
├── srv/                        # service definitions
├── config/                     # YAML parameter files
└── launch/                     # *.launch.py
```

MRS packages follow this exact layout. Learn it once.

## Do this — Step 2: Write the parameter YAML

Create `config/bringup.yaml`:

```yaml
/status_publisher:
  ros__parameters:
    publish_rate_hz: 2.0
```

The key structure matters. ROS 2 expects:

```
/<node_name>:
  ros__parameters:
    <param_name>: <value>
```

If your node is remapped or launched under a namespace, the key must
match the *final* node name (namespace + base name), not the class
name in the source.

> **Pitfall** — A wildcard key `/**:` applies to every node. Useful when
> you want to set `use_sim_time: true` globally, but dangerous for
> node-specific parameters: a wrongly-named parameter under `/**:` is
> silently applied to every node and silently ignored by the ones that
> did not declare it.

## Do this — Step 3: Write the launch file

Create `launch/bringup.launch.py`:

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rate_arg = DeclareLaunchArgument(
        "publish_rate_hz",
        default_value="2.0",
        description="Status publisher rate in Hz.",
    )

    params_file = PathJoinSubstitution([
        FindPackageShare("apriltag_landing"),
        "config", "bringup.yaml",
    ])

    publisher = Node(
        package="apriltag_landing",
        executable="status_publisher",
        name="status_publisher",
        parameters=[
            params_file,
            {"publish_rate_hz": LaunchConfiguration("publish_rate_hz")},
        ],
        output="screen",
    )

    listener = Node(
        package="apriltag_landing",
        executable="status_listener",
        name="status_listener",
        output="screen",
    )

    trigger = Node(
        package="apriltag_landing",
        executable="landing_trigger",
        name="landing_trigger",
        output="screen",
    )

    return LaunchDescription([rate_arg, publisher, listener, trigger])
```

Things to notice:

- **`generate_launch_description()`** is the entry point. ROS 2
  calls this function when you run `ros2 launch`. It must return a
  `LaunchDescription`.
- **Parameter precedence.** The `parameters=[file, dict]` list is
  applied in order — later entries override earlier ones. So the
  YAML supplies a base, and the command-line argument (passed through
  `LaunchConfiguration`) overrides it.
- **`FindPackageShare("apriltag_landing")`** — resolves to the
  package's `share/` install path, independent of where you cloned it.
  This is what makes your launch file portable.
- **`output="screen"`** — without this, the node's stdout/stderr goes
  to a log file you have to hunt for. With it, the lines appear in
  your terminal. Always set it when developing.

## Do this — Step 4: Tell CMake to install the extras

Open `CMakeLists.txt`. Replace the single existing `install(TARGETS
... DESTINATION ...)` block by adding two more install blocks:

```cmake
install(TARGETS
  status_publisher
  status_listener
  landing_trigger
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})
```

`colcon` only installs files you explicitly ask it to. The executables
go to `lib/`, anything else goes to `share/`. If you forget the second
block, `ros2 launch apriltag_landing bringup.launch.py` will reply
"file not found".

## Do this — Step 5: Build and run

```bash
$ cd ~/ros2_book_ws
$ colcon build --symlink-install
$ source ~/ros2_book_ws/install/setup.bash
$ ros2 launch apriltag_landing bringup.launch.py
```

Expected output (lines interleaved from three nodes):

```
[INFO] [launch]: All log files can be found below /home/you/.ros/log/...
[INFO] [status_publisher-1]: status_publisher started at 2.00 Hz
[INFO] [landing_trigger-3]: landing_trigger ready — call /uav1/start_landing
[INFO] [status_listener-2]: phase=0 (idle) altitude=0.00
[INFO] [status_listener-2]: phase=0 (idle) altitude=0.00
...
```

In a second terminal, call the service:

```bash
$ ros2 service call /uav1/start_landing apriltag_landing/srv/StartLanding
```

It works, from a single launch invocation.

Stop the launch with `Ctrl-C`. A single `Ctrl-C` sends SIGINT to every
child process. Wait up to two seconds for a clean shutdown before
launching again.

## Do this — Step 6: Override a parameter from the command line

```bash
$ ros2 launch apriltag_landing bringup.launch.py publish_rate_hz:=10.0
```

Expected:

```
[INFO] [status_publisher-1]: status_publisher started at 10.00 Hz
```

And `ros2 topic hz /uav1/status` in another terminal confirms ~10 Hz.

## Do this — Step 7: Include a launch file from another

Real projects have many launch files. A top-level
`simulation.launch.py` might include a `drone.launch.py` and a
`world.launch.py`. The mechanism is
`IncludeLaunchDescription`:

```python
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

included = IncludeLaunchDescription(
    PythonLaunchDescriptionSource([
        FindPackageShare("apriltag_landing"),
        "/launch/bringup.launch.py",
    ]),
    launch_arguments={
        "publish_rate_hz": "5.0",
    }.items(),
)
```

You will see this pattern in the MRS launch files from Chapter 7
onward. It is how the top-level `simulation.launch.py` composes the
Gazebo launch, the bridge launch, and the drone spawner launch.

## What can go wrong

### `Package 'apriltag_landing' not found`

You did not `source install/setup.bash`. Do it — in every terminal that
will run `ros2 launch`.

### `file not found: .../bringup.launch.py`

You did not add `install(DIRECTORY launch config ...)` to
`CMakeLists.txt`, or you did not rebuild after adding it.

### Parameter override is ignored

Two common causes:

1. The YAML key does not match the node's final name. If you set
   `name="my_publisher"` in the `Node(...)` block, the YAML key must
   be `/my_publisher:`, not `/status_publisher:`.
2. You passed the parameter file as a bare string instead of wrapping
   it in `PathJoinSubstitution` with `FindPackageShare`. Hard-coded
   paths that start with `/home/you/...` break when the package is
   installed anywhere else.

### `LaunchConfiguration` resolves to `<Substitution...>`

You tried to use a `LaunchConfiguration` outside of a context that
substitutes it (e.g., printing it with `print()`). Substitutions are
evaluated at launch time; they are opaque objects at Python-function
time. To inspect them during development, use the `OpaqueFunction`
trick, but for now just trust that `Node(parameters=[...])` handles
them correctly.

## Checkpoint

```
apriltag_landing/
├── CMakeLists.txt
├── config/
│   └── bringup.yaml
├── launch/
│   └── bringup.launch.py
├── msg/
│   └── UavStatus.msg
├── package.xml
├── src/
│   ├── landing_trigger.cpp
│   ├── status_listener.cpp
│   └── status_publisher.cpp
└── srv/
    └── StartLanding.srv
```

You can:

- Start multiple nodes with one command.
- Load parameters from YAML.
- Override parameters from the CLI.
- Include one launch file from another.

This is the structure every subsequent chapter assumes. In Chapter 4
we add TF2 — the mechanism that tells your nodes where things are in
space.
