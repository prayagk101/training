# Prerequisites

Before Chapter 1, verify every item below. If a check fails, fix it first.

## 1. Ubuntu version

```bash
$ lsb_release -a
```

Expected:

```
Distributor ID: Ubuntu
Description:    Ubuntu 24.04.x LTS
Release:        24.04
Codename:       noble
```

Anything other than 24.04 — stop and install Ubuntu 24.04. ROS 2 Jazzy is
only officially supported on Noble.

## 2. ROS 2 Jazzy

```bash
$ printenv ROS_DISTRO
```

Expected:

```
jazzy
```

If you see nothing, your shell is not sourcing ROS. Add this line to
`~/.bashrc`:

```bash
source /opt/ros/jazzy/setup.bash
```

Open a new terminal and check again.

## 3. The MRS UAV stack

```bash
$ ros2 pkg prefix mrs_uav_managers
```

Expected (exact path may differ):

```
/opt/ros/jazzy
```

If `Package not found`, the MRS stack is not installed. Follow the MRS
install instructions at
[https://github.com/ctu-mrs/mrs_uav_system](https://github.com/ctu-mrs/mrs_uav_system)
before continuing.

## 4. Gazebo Harmonic

```bash
$ gz sim --version
```

Expected:

```
Gazebo Sim, version 8.x.x
```

## 5. The Zenoh RMW implementation

```bash
$ dpkg -l ros-jazzy-rmw-zenoh-cpp | tail -1
```

Expected (version may differ):

```
ii  ros-jazzy-rmw-zenoh-cpp   0.2.x-1noble   amd64   ...
```

## 6. C++ toolchain

```bash
$ g++ --version
$ cmake --version
```

Expected: GCC 13.x or newer, CMake 3.28 or newer (both ship with Ubuntu
24.04).

## 7. Python and colcon

Even though we write C++, `colcon` — the ROS 2 build tool — runs on Python.

```bash
$ colcon version-check
```

Expected: a list of colcon extensions, all up-to-date.

## 8. The MRS simulator repository

Clone the repository you will work in:

```bash
$ mkdir -p ~/git
$ cd ~/git
$ git clone https://github.com/ctu-mrs/mrs_uav_gazebo_simulator.git
$ cd mrs_uav_gazebo_simulator
```

Throughout this book, `~/git/mrs_uav_gazebo_simulator` is referred to as
`$MRS_SIM`. If you cloned elsewhere, substitute accordingly.

## 9. Editor

Use what you like. VS Code with the C/C++ and CMake extensions is a
reasonable default.

---

If every check passed, you are ready for [Chapter 1](part1/ch01-first-node.md).
