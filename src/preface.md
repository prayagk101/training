# Preface

## Who this book is for

You have seen the letters "ROS 2" before, and you want to contribute to the
MRS UAV software stack. You have never written a node, never typed `colcon
build`, never published a topic. You want to go from that to writing a C++
node that lands a real-simulated quadrotor on an AprilTag — in one book, end
to end, without detours.

This book assumes:

- You can use a Linux terminal.
- You have written C++ before, at the level of "I can read and modify a
  class with methods, constructors, and `std::vector`". We do not assume
  familiarity with templates, move semantics, or CMake.
- You have Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, the MRS UAV stack,
  and `rmw_zenoh_cpp` already installed. If you do not, stop here and run
  the MRS installation script first — the [prerequisites](prerequisites.md)
  chapter shows how to verify your install.

## What you will build

One project, across every chapter: a simulation where a quadrotor takes off,
detects an AprilTag on the ground via its downward camera, flies above the
tag, and lands on it. By Chapter 14 you will have this running on your
machine. Every chapter adds one real capability to this project. No
throwaway exercises, no turtlesim.

## Why C++

The MRS UAV stack is written in C++. The performance-sensitive parts of any
modern robotics system — controllers, estimators, planners — are C++. Python
is welcome for scripts and prototypes (the `landing_node.py` in the MRS
repository is one), but if you want to read and modify `mrs_uav_managers`
source, you need C++. So we start there.

## How to read this book

Linearly. Each chapter depends on the previous. Every code block is shown
in full — no "fill this in" or "try it yourself". Every command has the
expected output next to it, so you know immediately whether something went
wrong. Each chapter ends with:

- **Checkpoint** — the state your project should be in.
- **What can go wrong** — real failure modes and their causes.

If your output differs from the expected output shown, *stop reading and
fix it before continuing*. Later chapters assume the earlier ones worked.

## Conventions

Throughout this book:

```bash
$ command you type
expected output from the terminal
```

A `$` at the start of a code line means "type this in a terminal". No `$`
means it is file content or continued output.

> **Note** — boxed notes like this clarify a subtle point.

> **Pitfall** — boxed warnings flag a mistake students commonly make here.

Key terms the first time they appear are *italicized*. They are then used
without further ceremony.
