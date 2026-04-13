# Chapter 2 — Messages, Services, and Parameters

## Goal

The Chapter 1 publisher emits a string. That is enough to prove the
wiring works but useless for a drone. By the end of this chapter your
`status_publisher` sends a structured message containing the drone's
current phase, altitude, and position; a separate node exposes a
`StartLanding` service; and the publish rate is a parameter you can
change without recompiling.

## What you will understand by the end

- When to use a topic and when to use a service.
- How a `.msg` file becomes a C++ header.
- How to build messages and executables in the same package.
- How to declare parameters, load them from YAML, and change them at
  runtime.
- How to inspect all of this from the command line.

## Theory

### Topic or service?

ROS 2 gives you two primary ways for nodes to talk, and they are not
interchangeable.

- A **topic** is a one-way stream. Publishers fire messages; subscribers
  receive whichever arrive. The publisher does not know who listens and
  does not wait for confirmation. Use topics for data that flows
  continuously: odometry at 100 Hz, a camera image at 30 Hz, a status
  heartbeat at 1 Hz.
- A **service** is a request-response pair. One side (the *server*)
  registers a handler; the other side (the *client*) sends a request
  and receives a reply. The client can wait for the reply. Use services
  for one-shot actions where the caller needs to know the outcome: arm
  the motors, take off, begin landing.

A good rule of thumb: if asking "what should I do if this call fails?"
produces an interesting answer, you want a service. If the answer is
"send it again next tick", you want a topic.

### Messages

A *message type* is the schema of what flows on a topic. You write it in
a `.msg` file — a tiny IDL — and the build system generates C++ headers
(and Python modules) from it. The `.msg` language has exactly one
feature: fields. Primitive types (`bool`, `int32`, `float64`, `string`,
...), fixed-size arrays, unbounded arrays, and references to other
messages (like `geometry_msgs/Point`).

### Parameters

Every node has a dictionary of named values — *parameters* — attached to
it at startup. You declare them in code, supply initial values from a
YAML file or command line, and change them at runtime with
`ros2 param set`. Use parameters for anything a user might want to tune
without touching source: control gains, topic names, rates, thresholds.

That is all the vocabulary you need.

## What we are building

1. A custom message `UavStatus.msg` with:
   - `uint8 phase` (0 = idle, 1 = armed, 2 = flying, 3 = landing).
   - `string phase_name` for human-readable logs.
   - `geometry_msgs/Point position`.
   - `float32 altitude`.
2. A service `StartLanding.srv` with an empty request and a
   `bool accepted` / `string message` response.
3. A parameter `publish_rate_hz` (default 1.0) that controls how often
   `status_publisher` fires its timer.

## Do this — Step 1: Define the custom message

From the package root:

```bash
$ cd ~/ros2_book_ws/src/apriltag_landing
$ mkdir msg
$ touch msg/UavStatus.msg
```

Open `msg/UavStatus.msg`. Type this:

```
uint8 PHASE_IDLE    = 0
uint8 PHASE_ARMED   = 1
uint8 PHASE_FLYING  = 2
uint8 PHASE_LANDING = 3

uint8                  phase
string                 phase_name
geometry_msgs/Point    position
float32                altitude
```

Four things to notice:

- Lines with `=` are *constants*. They compile into
  `static constexpr uint8_t PHASE_IDLE = 0` on the C++ side. Use them
  instead of magic numbers.
- Types and field names are separated by whitespace; any amount is fine.
- `geometry_msgs/Point` is a foreign type — we must depend on the
  `geometry_msgs` package.
- Field names are `snake_case`, always.

## Do this — Step 2: Define the service

```bash
$ mkdir srv
$ touch srv/StartLanding.srv
```

A `.srv` file has two halves separated by `---`:

```
---
bool    accepted
string  message
```

The request is empty (the upper half). The response has two fields.
"Empty request" is common for services that are really just triggers —
and in fact `std_srvs/Trigger` exists for exactly this shape, but
defining your own now teaches the machinery.

## Do this — Step 3: Wire up message generation

Open `CMakeLists.txt`. Replace its content with:

```cmake
cmake_minimum_required(VERSION 3.8)
project(apriltag_landing)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/UavStatus.msg"
  "srv/StartLanding.srv"
  DEPENDENCIES geometry_msgs builtin_interfaces
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)

add_executable(status_publisher src/status_publisher.cpp)
ament_target_dependencies(status_publisher rclcpp std_msgs geometry_msgs)
target_link_libraries(status_publisher "${cpp_typesupport_target}")

add_executable(status_listener src/status_listener.cpp)
ament_target_dependencies(status_listener rclcpp std_msgs)
target_link_libraries(status_listener "${cpp_typesupport_target}")

add_executable(landing_trigger src/landing_trigger.cpp)
ament_target_dependencies(landing_trigger rclcpp)
target_link_libraries(landing_trigger "${cpp_typesupport_target}")

install(TARGETS
  status_publisher
  status_listener
  landing_trigger
  DESTINATION lib/${PROJECT_NAME})

ament_package()
```

Three new pieces:

- **`rosidl_generate_interfaces(...)`** — the actual invocation that
  walks your `.msg` and `.srv` files and generates C++ headers. The
  `DEPENDENCIES` line lists any foreign packages referenced inside
  those files.
- **`rosidl_get_typesupport_target(cpp_typesupport_target ...)`** —
  captures the generated CMake target name. Same-package executables
  must link against this, not against `${PROJECT_NAME}` directly.
- **`target_link_libraries(... "${cpp_typesupport_target}")`** — the
  link step that lets an executable in this package use the messages
  generated in this package.

This last piece is a common stumbling block: tutorials often show
projects that put messages in a separate package. When you combine
both, you need the `typesupport_target` dance. This is the only
chapter where we will see it.

Now `package.xml`. Replace its body — everything between
`<package format="3">` and `</package>` — with:

```xml
  <name>apriltag_landing</name>
  <version>0.0.0</version>
  <description>Precision landing on an AprilTag.</description>
  <maintainer email="you@todo.todo">you</maintainer>
  <license>Apache-2.0</license>

  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>

  <depend>rclcpp</depend>
  <depend>std_msgs</depend>
  <depend>geometry_msgs</depend>
  <depend>builtin_interfaces</depend>

  <exec_depend>rosidl_default_runtime</exec_depend>

  <member_of_group>rosidl_interface_packages</member_of_group>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
```

Four new lines matter:

- `<buildtool_depend>rosidl_default_generators</buildtool_depend>` — the
  code generator tool.
- `<exec_depend>rosidl_default_runtime</exec_depend>` — runtime
  support for the generated types. Must be `exec_depend`, not `depend`.
- `<member_of_group>rosidl_interface_packages</member_of_group>` —
  announces that this package exports messages. Without this line the
  generator never runs and your `.msg` files are silently ignored.
- `<depend>geometry_msgs</depend>` etc. — any foreign type your `.msg`
  files reference.

> **Pitfall** — If you ever add a new `.msg` file and your build says
> `file not found` when including its header, check that
> `<member_of_group>` line. It is the most common cause.

## Do this — Step 4: Rewrite the publisher to send `UavStatus`

Replace `src/status_publisher.cpp` with:

```cpp
#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include "apriltag_landing/msg/uav_status.hpp"

using namespace std::chrono_literals;
using apriltag_landing::msg::UavStatus;

class StatusPublisher : public rclcpp::Node
{
public:
  StatusPublisher() : Node("status_publisher")
  {
    this->declare_parameter<double>("publish_rate_hz", 1.0);

    double rate = this->get_parameter("publish_rate_hz").as_double();
    auto period = std::chrono::duration<double>(1.0 / rate);

    publisher_ = this->create_publisher<UavStatus>("/uav1/status", 10);
    timer_ = this->create_wall_timer(
        period, [this]() { this->publish_status(); });

    RCLCPP_INFO(this->get_logger(),
                "status_publisher started at %.2f Hz", rate);
  }

private:
  void publish_status()
  {
    auto msg = UavStatus();
    msg.phase       = UavStatus::PHASE_IDLE;
    msg.phase_name  = "idle";
    msg.position.x  = 0.0;
    msg.position.y  = 0.0;
    msg.position.z  = 0.0;
    msg.altitude    = 0.0f;
    publisher_->publish(msg);
  }

  rclcpp::Publisher<UavStatus>::SharedPtr publisher_;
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

What changed:

- **`#include "apriltag_landing/msg/uav_status.hpp"`** — the header
  generated from our `.msg`. Naming pattern: package → lowercase, `msg`
  subdir, file in lowercase with `.hpp`.
- **`declare_parameter<double>("publish_rate_hz", 1.0)`** — announce a
  parameter and its default. Every parameter must be declared before it
  is read, otherwise `get_parameter` raises.
- **`get_parameter(...).as_double()`** — retrieve the current value.
  The `.as_T()` accessor must match the declared type.

Update `src/status_listener.cpp` the same way:

```cpp
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "apriltag_landing/msg/uav_status.hpp"

using apriltag_landing::msg::UavStatus;

class StatusListener : public rclcpp::Node
{
public:
  StatusListener() : Node("status_listener")
  {
    subscription_ = this->create_subscription<UavStatus>(
        "/uav1/status", 10,
        [this](UavStatus::SharedPtr msg) {
          RCLCPP_INFO(this->get_logger(),
                      "phase=%u (%s) altitude=%.2f",
                      msg->phase, msg->phase_name.c_str(), msg->altitude);
        });
  }

private:
  rclcpp::Subscription<UavStatus>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StatusListener>());
  rclcpp::shutdown();
  return 0;
}
```

## Do this — Step 5: Write the service server

Create `src/landing_trigger.cpp`:

```cpp
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include "apriltag_landing/srv/start_landing.hpp"

using apriltag_landing::srv::StartLanding;

class LandingTrigger : public rclcpp::Node
{
public:
  LandingTrigger() : Node("landing_trigger")
  {
    service_ = this->create_service<StartLanding>(
        "/uav1/start_landing",
        [this](const std::shared_ptr<StartLanding::Request>  request,
               const std::shared_ptr<StartLanding::Response> response) {
          (void) request;  // empty request
          RCLCPP_INFO(this->get_logger(), "start_landing called");
          response->accepted = true;
          response->message  = "landing approved";
        });

    RCLCPP_INFO(this->get_logger(),
                "landing_trigger ready — call /uav1/start_landing");
  }

private:
  rclcpp::Service<StartLanding>::SharedPtr service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LandingTrigger>());
  rclcpp::shutdown();
  return 0;
}
```

New piece: **`create_service<T>(name, callback)`**. The callback takes
two shared-pointer arguments — request and response — and mutates the
response in place. The framework sends the response when the callback
returns.

## Do this — Step 6: Build

```bash
$ cd ~/ros2_book_ws
$ colcon build --symlink-install
```

Expected output (abridged):

```
Starting >>> apriltag_landing
Finished <<< apriltag_landing [6.8s]

Summary: 1 package finished [7.1s]
```

The first build after adding `.msg` and `.srv` files is slow because
the generator runs. Subsequent builds are fast again.

If you see `fatal error: 'apriltag_landing/msg/uav_status.hpp' file
not found`, you forgot either the `rosidl_generate_interfaces` call in
`CMakeLists.txt` or the `<member_of_group>` line in `package.xml`.
Fix and rebuild.

## Do this — Step 7: Inspect the interfaces

Source and look around:

```bash
$ source ~/ros2_book_ws/install/setup.bash
$ ros2 interface show apriltag_landing/msg/UavStatus
```

Expected:

```
uint8 PHASE_IDLE    = 0
uint8 PHASE_ARMED   = 1
uint8 PHASE_FLYING  = 2
uint8 PHASE_LANDING = 3

uint8 phase
string phase_name
geometry_msgs/Point position
    float64 x
    float64 y
    float64 z
float32 altitude
```

Note how `geometry_msgs/Point` is expanded inline — `ros2 interface
show` recursively resolves foreign types.

```bash
$ ros2 interface show apriltag_landing/srv/StartLanding
```

Expected:

```
---
bool accepted
string message
```

## Do this — Step 8: Run everything

Terminal 1 — publisher at 2 Hz via command-line parameter:

```bash
$ ros2 run apriltag_landing status_publisher --ros-args -p publish_rate_hz:=2.0
```

Expected:

```
[INFO] [...] [status_publisher]: status_publisher started at 2.00 Hz
```

Terminal 2 — listener:

```bash
$ ros2 run apriltag_landing status_listener
```

Expected, twice per second:

```
[INFO] [...] [status_listener]: phase=0 (idle) altitude=0.00
[INFO] [...] [status_listener]: phase=0 (idle) altitude=0.00
```

Terminal 3 — service server:

```bash
$ ros2 run apriltag_landing landing_trigger
```

Expected:

```
[INFO] [...] [landing_trigger]: landing_trigger ready — call /uav1/start_landing
```

Terminal 4 — call the service:

```bash
$ ros2 service call /uav1/start_landing apriltag_landing/srv/StartLanding
```

Expected:

```
requester: making request: apriltag_landing.srv.StartLanding_Request()

response:
apriltag_landing.srv.StartLanding_Response(accepted=True, message='landing approved')
```

And in terminal 3 you should see:

```
[INFO] [...] [landing_trigger]: start_landing called
```

## Do this — Step 9: Change parameters at runtime

While the publisher is still running, open yet another terminal and
ask it about its parameters:

```bash
$ source ~/ros2_book_ws/install/setup.bash
$ ros2 param list /status_publisher
```

Expected:

```
/status_publisher:
  publish_rate_hz
  qos_overrides./parameter_events.publisher.depth
  ...
  use_sim_time
```

Read and then change the rate:

```bash
$ ros2 param get /status_publisher publish_rate_hz
Double value is: 2.0

$ ros2 param set /status_publisher publish_rate_hz 5.0
Set parameter successful
```

> **Pitfall** — You just "set" the parameter, but nothing in the
> publisher is watching for the change. The timer was created once in
> the constructor at 2 Hz. To actually react to runtime changes, a node
> must register a *parameter callback*. We skip that machinery now but
> return to it in Chapter 9 when controller gains need live tuning.

## What can go wrong

### `rosidl_generate_interfaces` runs but the header is missing

Ninety percent of the time: `<member_of_group>rosidl_interface_packages</member_of_group>`
is missing from `package.xml`. The remaining ten percent: the filename
case in your `.msg` file does not match what you `#include` — the
lowercase-with-underscores transformation is strict.

### `No executable found`

`colcon build` succeeded but `ros2 run apriltag_landing <x>` says
"No executable found". You did not add the executable to the `install(TARGETS
...)` block in `CMakeLists.txt`. Re-build after fixing.

### Service call hangs

`ros2 service call` prints `waiting for service to become available`
and never returns. Three causes, in order:

1. The server node is not running. Run `ros2 service list` in another
   terminal and check the service is there.
2. Different `ROS_DOMAIN_ID` between server and client terminals.
3. You are on `rmw_zenoh_cpp`. Zenoh has known service-discovery
   issues. Unset `RMW_IMPLEMENTATION` for now — we return to Zenoh in
   Chapter 10.

### `get_parameter` raises `ParameterNotDeclaredException`

You called `get_parameter` without calling `declare_parameter` first.
Always declare before use. A parameter that is set from the command
line but never declared is silently ignored at best, exception at worst.

## Checkpoint

Your package now contains:

```
apriltag_landing/
├── CMakeLists.txt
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

- Define a custom message and service in a package that also builds
  executables.
- Read a parameter and change it at runtime.
- Inspect any message, service, or parameter from the command line.

In Chapter 3 we stop launching nodes by hand: a single launch file will
start the publisher, listener, and service server with parameters loaded
from YAML.
