# Chapter 1 — Your First Node

## Goal

Write, compile, and run your first ROS 2 C++ node. Watch it talk to a
second node. Understand what those words — *node*, *topic*, *message* —
actually mean.

## What you will understand by the end

- What a ROS 2 node is, and what it is *not*.
- The relationship between a node, a process, and an executable.
- Why topics exist and what flows through them.
- How to inspect a running system with `ros2 topic` commands.

## Theory (½ page)

A **node** is a Linux process that has agreed to speak the ROS 2 protocol.
That is all. It is not magic. You can look at it with `ps`, kill it with
`Ctrl-C`, attach `gdb` to it. The only thing that distinguishes a ROS 2
node from a plain C++ program is that its `main()` hands control to the
`rclcpp` library, which:

1. Discovers other nodes on the network.
2. Moves serialized messages between them.
3. Calls your callbacks when messages arrive.

A **topic** is a named channel. Any node can publish to a topic; any
number of nodes can subscribe to it. Messages travel in one direction only:
publisher → subscriber. There is no reply. A topic has a fixed message
type — once `/uav1/status` is decided to be a `std_msgs/String`, every
publisher on that topic must send strings.

A **message** is a C++ struct with extra machinery for serialization. The
definition is in a `.msg` file (we will write our own in Chapter 2); the
C++ header is generated at build time.

That is the entire vocabulary you need right now.

## What we are building

A *status publisher*: a node that sends the string `"heartbeat"` on the
topic `/uav1/status` once per second. Then a *status listener* that
subscribes and prints what it receives. In Chapter 13 the landing node
will subscribe to a richer version of this same topic.

## Do this — Step 1: Create a workspace

Every ROS 2 project lives in a **workspace**: a directory with a `src/`
subdirectory that holds one or more *packages*. Make one now:

```bash
$ mkdir -p ~/ros2_book_ws/src
$ cd ~/ros2_book_ws
```

You will use this workspace for the rest of the book.

## Do this — Step 2: Create a package

A **package** is the smallest unit that `colcon` can build. A package is
just a directory with a `package.xml` and either a `CMakeLists.txt` (for
C++) or a `setup.py` (for Python). We use C++ throughout.

```bash
$ cd ~/ros2_book_ws/src
$ ros2 pkg create --build-type ament_cmake --license Apache-2.0 apriltag_landing
```

Expected output:

```
going to create a new package
package name: apriltag_landing
destination directory: /home/you/ros2_book_ws/src
package format: 3
version: 0.0.0
description: TODO: Package description
maintainer: ['you <you@todo.todo>']
licenses: ['Apache-2.0']
build type: ament_cmake
creating folder ./apriltag_landing
creating ./apriltag_landing/package.xml
creating source and include folder
creating folder ./apriltag_landing/src
creating folder ./apriltag_landing/include/apriltag_landing
creating ./apriltag_landing/CMakeLists.txt
```

Look at what was created:

```bash
$ ls apriltag_landing
CMakeLists.txt  include  package.xml  src
```

This `apriltag_landing` package will grow, chapter by chapter, into the
final landing project.

## Do this — Step 3: Write the publisher

Create the file `src/status_publisher.cpp`:

```bash
$ cd ~/ros2_book_ws/src/apriltag_landing
$ touch src/status_publisher.cpp
```

Open it in your editor and type this in full. Do not copy-paste yet; type
it so your fingers learn the shape.

```cpp
#include <chrono>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;

class StatusPublisher : public rclcpp::Node
{
public:
  StatusPublisher() : Node("status_publisher")
  {
    publisher_ = this->create_publisher<std_msgs::msg::String>(
        "/uav1/status", 10);

    timer_ = this->create_wall_timer(
        1s, [this]() { this->publish_status(); });

    RCLCPP_INFO(this->get_logger(), "status_publisher started");
  }

private:
  void publish_status()
  {
    auto msg = std_msgs::msg::String();
    msg.data = "heartbeat";
    publisher_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "sent: '%s'", msg.data.c_str());
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StatusPublisher>());
  rclcpp::shutdown();
  return 0;
}
```

Now read it line by line:

- **`#include <rclcpp/rclcpp.hpp>`** — the ROS 2 C++ client library. Every
  ROS 2 C++ program includes this.
- **`#include <std_msgs/msg/string.hpp>`** — the generated header for the
  `std_msgs/String` message type. Notice the pattern: the `.msg` file
  `std_msgs/msg/String.msg` becomes the C++ header
  `std_msgs/msg/string.hpp`, and the type is `std_msgs::msg::String`.
- **`class StatusPublisher : public rclcpp::Node`** — nodes in C++ are
  classes that inherit from `rclcpp::Node`. The name you pass to the
  `Node` constructor (`"status_publisher"`) is what other nodes see when
  they inspect the graph.
- **`create_publisher<std_msgs::msg::String>("/uav1/status", 10)`** —
  registers a publisher on the topic `/uav1/status`. The `10` is the
  queue depth: if subscribers are slow, up to 10 messages can be buffered
  before older ones are dropped.
- **`create_wall_timer(1s, ...)`** — calls the given lambda every 1
  second. `1s` is a `std::chrono_literals` shorthand for
  `std::chrono::seconds(1)`.
- **`rclcpp::spin(...)`** — hands control to the executor, which listens
  for events (timer, subscriptions, services) and calls your callbacks.
  Returns only when `rclcpp::shutdown()` is called (or `Ctrl-C`).
- **`RCLCPP_INFO(logger, fmt, args...)`** — a `printf`-style logger that
  sends messages through the ROS logging system. Prefer this over `std::cout`.

> **Note** — We hold the publisher and timer in `SharedPtr` members. If
> they go out of scope, their callbacks stop firing. This is a common
> beginner mistake: do not declare them as locals inside the constructor.

## Do this — Step 4: Write the subscriber

Create `src/status_listener.cpp`:

```cpp
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

class StatusListener : public rclcpp::Node
{
public:
  StatusListener() : Node("status_listener")
  {
    subscription_ = this->create_subscription<std_msgs::msg::String>(
        "/uav1/status", 10,
        [this](std_msgs::msg::String::SharedPtr msg) {
          RCLCPP_INFO(this->get_logger(), "got: '%s'", msg->data.c_str());
        });
  }

private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StatusListener>());
  rclcpp::shutdown();
  return 0;
}
```

Two new things:

- **`create_subscription<T>(topic, qos, callback)`** — registers a
  callback that the executor calls whenever a message arrives.
- **`std_msgs::msg::String::SharedPtr msg`** — the callback receives a
  `shared_ptr` to the message. The pointer is the convention; it avoids
  copying and lets you hand the message to another thread if needed.

## Do this — Step 5: Tell CMake to build them

Open `CMakeLists.txt`. Replace its content with this:

```cmake
cmake_minimum_required(VERSION 3.8)
project(apriltag_landing)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(status_publisher src/status_publisher.cpp)
ament_target_dependencies(status_publisher rclcpp std_msgs)

add_executable(status_listener src/status_listener.cpp)
ament_target_dependencies(status_listener rclcpp std_msgs)

install(TARGETS
  status_publisher
  status_listener
  DESTINATION lib/${PROJECT_NAME})

ament_package()
```

Every new executable follows the same three-line pattern: `add_executable`,
`ament_target_dependencies`, and an entry in the `install` block.

Open `package.xml` and add these lines inside the `<package>` tag, just
below the existing `<buildtool_depend>ament_cmake</buildtool_depend>` line:

```xml
<depend>rclcpp</depend>
<depend>std_msgs</depend>
```

The `<depend>` tag means "need this at both build time and run time".

## Do this — Step 6: Build

From the workspace root:

```bash
$ cd ~/ros2_book_ws
$ colcon build --symlink-install
```

Expected output (abridged):

```
Starting >>> apriltag_landing
Finished <<< apriltag_landing [4.2s]

Summary: 1 package finished [4.5s]
```

> **Pitfall** — `colcon` must be run from the workspace root
> (`ros2_book_ws`), **never** from inside `src/` or a package directory.
> If you see `Finished <<< ... 0 packages`, you are in the wrong place.

The `--symlink-install` flag makes `colcon` symlink installed files
instead of copying them. When you later edit a launch file or YAML, you do
not need to re-run `colcon build` — the change is picked up immediately.

## Do this — Step 7: Source the workspace

Each terminal that wants to run your executables must first "source" the
overlay:

```bash
$ source ~/ros2_book_ws/install/setup.bash
```

This is separate from the `source /opt/ros/jazzy/setup.bash` you put in
your `~/.bashrc`. The two stack: ROS core first, your workspace on top.

> **Note** — The `setup.bash` files prepend paths. If you source several
> workspaces, the most recently sourced takes precedence. For most of
> this book you will source only `jazzy` (via `~/.bashrc`) and
> `ros2_book_ws`.

You will forget to source often. When a `ros2 run` suddenly says
"Package not found", your first thought should be "did I source?".

## Do this — Step 8: Run the publisher

```bash
$ ros2 run apriltag_landing status_publisher
```

Expected output, appearing once per second:

```
[INFO] [1716131001.123456789] [status_publisher]: status_publisher started
[INFO] [1716131002.124567890] [status_publisher]: sent: 'heartbeat'
[INFO] [1716131003.125678901] [status_publisher]: sent: 'heartbeat'
...
```

Leave this terminal running.

## Do this — Step 9: Run the listener in a second terminal

Open a new terminal. Source the workspace again (new shells do not
inherit your source):

```bash
$ source ~/ros2_book_ws/install/setup.bash
$ ros2 run apriltag_landing status_listener
```

Expected output:

```
[INFO] [1716131010.000000000] [status_listener]: got: 'heartbeat'
[INFO] [1716131011.000000000] [status_listener]: got: 'heartbeat'
...
```

The listener printed the messages the publisher sent. You have a two-node
ROS 2 system running.

## Do this — Step 10: Inspect with the CLI

Open a third terminal and source. Without stopping the two running nodes,
explore:

```bash
$ ros2 node list
```

Expected:

```
/status_listener
/status_publisher
```

```bash
$ ros2 topic list
```

Expected:

```
/parameter_events
/rosout
/uav1/status
```

(The first two appear automatically for every ROS 2 system.)

```bash
$ ros2 topic info /uav1/status
```

Expected:

```
Type: std_msgs/msg/String
Publisher count: 1
Subscription count: 1
```

```bash
$ ros2 topic echo /uav1/status
```

Expected, once per second:

```
data: heartbeat
---
data: heartbeat
---
```

`Ctrl-C` when you have seen enough.

```bash
$ ros2 topic hz /uav1/status
```

Expected:

```
average rate: 1.000
  min: 0.999s max: 1.001s std dev: 0.00050s window: 2
```

The rate confirms the 1 Hz timer is firing on schedule.

These four commands — `node list`, `topic list`, `topic info`,
`topic echo` — are the four you will use every day. Burn them into your
fingers.

## What can go wrong

### `ros2: command not found`

You did not source `/opt/ros/jazzy/setup.bash`. Either run it in this
shell or add it to `~/.bashrc` and open a new terminal.

### `Package 'apriltag_landing' not found`

You did not source the workspace, or you sourced the wrong one.
Re-run:

```bash
$ source ~/ros2_book_ws/install/setup.bash
```

### `colcon build` finishes with zero packages

You ran `colcon build` from the wrong directory. `cd` to
`~/ros2_book_ws` (the directory that contains `src/`) and try again.

### The listener prints nothing

Three possibilities, in order of likelihood:

1. Different topic names. Run `ros2 topic list` in a third terminal and
   confirm both nodes are looking at `/uav1/status`.
2. Different `ROS_DOMAIN_ID`. Run `printenv ROS_DOMAIN_ID` in both
   terminals; they must match (or both be unset).
3. The Zenoh daemon is not running and you have `RMW_IMPLEMENTATION`
   set to `rmw_zenoh_cpp`. For Chapter 1 we assume the default RMW
   (Fast DDS) — unset it for now:

   ```bash
   $ unset RMW_IMPLEMENTATION
   ```

   Kill and restart both nodes. We return to Zenoh in Chapter 10.

### Compile error on `RCLCPP_INFO`

You missed `#include <rclcpp/rclcpp.hpp>` or forgot to call it from inside
a method of a class that inherits `rclcpp::Node`. The first argument to
`RCLCPP_INFO` must be a logger, which `this->get_logger()` provides.

## Checkpoint

Your workspace now looks like:

```
~/ros2_book_ws/
├── build/           (colcon output, do not touch)
├── install/         (colcon output, do not touch)
├── log/             (colcon output, do not touch)
└── src/
    └── apriltag_landing/
        ├── CMakeLists.txt
        ├── package.xml
        ├── include/apriltag_landing/
        └── src/
            ├── status_publisher.cpp
            └── status_listener.cpp
```

You can:

- Build with `colcon build --symlink-install`.
- Run either executable with `ros2 run apriltag_landing <name>`.
- Inspect a running system with `ros2 node list` and `ros2 topic ...`.

In Chapter 2 we extend the status message with structured data — the
drone's current state and position — and introduce services and
parameters.
