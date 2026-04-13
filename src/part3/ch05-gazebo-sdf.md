# Chapter 5 — Gazebo Harmonic and SDF

## Goal

Run Gazebo Harmonic, understand the SDF file format, and write the
AprilTag model that sits on the ground in every subsequent chapter. By
the end you have a flat green world with a textured 0.6 m AprilTag at
`(3, 0, 0.001)`, visible in the Gazebo viewer.

## What you will understand by the end

- What Gazebo Harmonic is and how it differs from Gazebo Classic and
  Ignition.
- What SDF is and why it is verbose.
- Links, visuals, collisions, and the minimum an SDF model needs.
- PBR materials: albedo maps, and why the OGRE2 render engine is
  required for them.
- The Gazebo GUI configuration file and how to override it.

## Theory

### Which Gazebo?

- **Gazebo Classic** (gazebo11) — the one everyone used from 2012 to
  about 2022. End of life 2025. Do not use for new projects.
- **Ignition Gazebo** — the 2019-2022 rewrite. Named "Ignition" for
  confusing trademark reasons.
- **Gazebo Harmonic** — the same codebase, renamed again in 2023.
  `gz` is the CLI (not `gazebo`, not `ign`). This is what MRS uses.

Throughout this book, "Gazebo" means Harmonic.

### SDF

**Simulation Description Format.** An XML language for describing
worlds, models, sensors, and physics parameters. Invented by the
Gazebo team; used only by Gazebo. URDF (the ROS-native format) is
less expressive — it cannot describe worlds, has no sensor blocks,
and fewer physics features. MRS uses SDF throughout.

SDF is verbose. Where ROS parameter files are YAML, SDF is XML with
long tag names and lots of nesting. Learn to read it, accept the
verbosity, move on.

### Links, visuals, collisions

A **model** is a named thing in the world. It has one or more
**links** (rigid bodies). Each link may have:

- Zero or more **visuals** — what the viewer renders.
- Zero or more **collisions** — what the physics engine uses for
  contact.
- An **inertial** — mass and inertia tensor. Skippable for static
  objects.

Visuals and collisions are separate because you often want a pretty
high-poly mesh for rendering and a cheap simple box for physics.

### PBR materials and OGRE2

Gazebo Harmonic supports two render engines: OGRE1 and OGRE2. PBR
(*physically based rendering*) materials with albedo/normal/roughness
maps only work in OGRE2. The server's GUI config must select OGRE2
for textures to appear; OGRE1 will silently render the model a flat
color.

## What we are building

- An empty world: a ground plane, a sun, and sky settings.
- An AprilTag model: a 0.6 × 0.6 × 0.001 m box with the tag's bitmap
  as an albedo map.
- A GUI config that opens a sensible layout.

## Do this — Step 1: Run an empty Gazebo

Gazebo ships a stock empty world. Run it to confirm your install:

```bash
$ gz sim -r empty.sdf
```

The `-r` flag means "run on start" — without it, the simulation opens
paused. Expected: a grey world with a sun, a ground plane, and the
Gazebo toolbar. Close the window (`Ctrl-C` in the terminal will
also kill it).

## Do this — Step 2: Write a minimal world

Create a working directory for simulation assets:

```bash
$ cd ~/ros2_book_ws/src/apriltag_landing
$ mkdir -p worlds models
```

Create `worlds/apriltag.sdf`:

```xml
<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="apriltag_world">

    <physics name="1ms" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground">
      <static>true</static>
      <link name="ground_link">
        <collision name="ground_collision">
          <geometry><plane>
            <normal>0 0 1</normal>
            <size>100 100</size>
          </plane></geometry>
        </collision>
        <visual name="ground_visual">
          <geometry><plane>
            <normal>0 0 1</normal>
            <size>100 100</size>
          </plane></geometry>
          <material>
            <ambient>0.3 0.5 0.3 1</ambient>
            <diffuse>0.3 0.6 0.3 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

  </world>
</sdf>
```

What each block does:

- **`<physics>`** — sets the simulation step. `max_step_size: 0.001`
  means 1 ms per physics tick; at RTF 1.0 the sim runs at wall-clock
  speed.
- **`<plugin>`** (four of them) — physics, scene broadcasting (so
  clients can see what is in the world), sensor simulation, and user
  commands (so external tools can spawn things). The render engine
  choice lives inside the sensors plugin.
- **`<light>`** — a directional sun.
- **`<model name="ground">`** — a static infinite plane with a green
  diffuse material. Matches what you saw in `empty.sdf`.

Run it:

```bash
$ gz sim -r worlds/apriltag.sdf
```

Expected: a green ground plane, a sun, no tag yet.

## Do this — Step 3: Get an AprilTag bitmap

The AprilTag visual is a black-and-white square barcode. The `apriltag`
library ships the bitmaps for every family in `/opt/ros/jazzy/share/`.
For family 36h11, tag id 0 is the one we use.

```bash
$ mkdir -p models/apriltag_36h11_id0/materials/textures
$ find / -name "tag36_11_00000.png" 2>/dev/null
```

Expected: a path under `/opt/ros/jazzy/share/apriltag/`. Copy it:

```bash
$ cp /opt/ros/jazzy/share/apriltag/tags/tag36_11_00000.png \
     models/apriltag_36h11_id0/materials/textures/albedo.png
```

If the file is not there, the MRS simulator repository already ships
a copy — look under `$MRS_SIM/tmux/apriltag_landing/models`.

## Do this — Step 4: Write the AprilTag model SDF

Create `models/apriltag_36h11_id0/model.config`:

```xml
<?xml version="1.0"?>
<model>
  <name>apriltag_36h11_id0</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>AprilTag 36h11 id 0, 0.6 m across.</description>
</model>
```

Every Gazebo model needs a `model.config` — it tells Gazebo the
manifest and the SDF entry point.

Create `models/apriltag_36h11_id0/model.sdf`:

```xml
<?xml version="1.0" ?>
<sdf version="1.9">
  <model name="apriltag_36h11_id0">
    <static>true</static>
    <link name="tag_link">
      <visual name="tag_visual">
        <geometry>
          <box><size>0.6 0.6 0.001</size></box>
        </geometry>
        <material>
          <pbr>
            <metal>
              <albedo_map>
                model://apriltag_36h11_id0/materials/textures/albedo.png
              </albedo_map>
            </metal>
          </pbr>
        </material>
      </visual>
      <collision name="tag_collision">
        <geometry>
          <box><size>0.6 0.6 0.001</size></box>
        </geometry>
      </collision>
    </link>
  </model>
</sdf>
```

The `<pbr><metal><albedo_map>` nesting is the PBR-in-SDF syntax.
`model://apriltag_36h11_id0/...` is a URI that resolves via Gazebo's
`GZ_SIM_RESOURCE_PATH` environment variable — `model://foo` becomes
`<resource-path>/foo`.

## Do this — Step 5: Register the model directory

Gazebo only finds your model if the parent directory is on
`GZ_SIM_RESOURCE_PATH`:

```bash
$ export GZ_SIM_RESOURCE_PATH=~/ros2_book_ws/src/apriltag_landing/models:$GZ_SIM_RESOURCE_PATH
```

Add this to your `~/.bashrc` if you are tired of typing it. For the
tmuxinator session (Chapter 14) we will set it in the `pre_window`
block instead.

## Do this — Step 6: Include the model in the world

Back in `worlds/apriltag.sdf`, before the closing `</world>`, add:

```xml
    <include>
      <uri>model://apriltag_36h11_id0</uri>
      <pose>3 0 0.001 0 0 0</pose>
    </include>
```

`<pose>x y z roll pitch yaw</pose>` in metres and radians. The tag
sits at `(3, 0)` 1 mm above the ground so it does not z-fight with
the green plane.

Run the world:

```bash
$ gz sim -r worlds/apriltag.sdf
```

Expected: the green plane, the sun, and a black-and-white AprilTag at
`(3, 0, 0)`. If the tag is a flat grey square, see the OGRE pitfall
below.

## Do this — Step 7: Customize the GUI layout

Every time you open Gazebo, you probably want the same windows in the
same positions: Entity Tree on the right, Component Inspector below
it, Image Display at the bottom-left. A `gui.config` file describes
this.

Gazebo Harmonic reads its GUI config from
`~/.gz/sim/8/gui.config` by default. Create one:

```bash
$ mkdir -p ~/.gz/sim/8
$ touch ~/.gz/sim/8/gui.config
```

For now, fill it with a minimal 3D-view-only config (you'll extend it
in Chapter 7 with an image panel):

```xml
<?xml version="1.0"?>
<plugin filename="MinimalScene" name="3D View">
  <gz-gui>
    <title>3D View</title>
    <property type="string" key="state">docked</property>
  </gz-gui>
  <engine>ogre2</engine>
  <scene>scene</scene>
  <camera_pose>-4 -4 3 0 0.3 0.7</camera_pose>
</plugin>
<plugin filename="EntityTree" name="Entity tree">
  <gz-gui>
    <property type="string" key="state">docked</property>
  </gz-gui>
</plugin>
<plugin filename="WorldControl" name="World control">
  <gz-gui>
    <property type="string" key="state">floating</property>
    <property type="bool" key="showTitleBar">false</property>
    <property type="double" key="height">72</property>
  </gz-gui>
  <play_pause>true</play_pause>
  <step>true</step>
</plugin>
```

> **Pitfall** — There is no `GZ_GUI_CONFIG_PATH` environment variable.
> Gazebo Harmonic reads the GUI config from
> `~/.gz/sim/8/gui.config` unconditionally, or from a path you pass
> with `--gui-config <path>`. If you set `GZ_GUI_CONFIG_PATH`,
> Gazebo silently ignores it. This confuses thousands of people per
> year. To ship a project-specific GUI, either check in a
> `gui.config` and copy it into `~/.gz/sim/8/` before launch, or pass
> `--gui-config` on the CLI.

## Do this — Step 8: Spawn a model via the service

Running the world is one way. A more common workflow in MRS launches
the world empty and spawns models later via the service interface:

```bash
$ gz service -s /world/apriltag_world/create \
    --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean \
    --timeout 2000 \
    --req 'sdf_filename: "model://apriltag_36h11_id0", pose: {position: {x: 5, y: 1, z: 0.001}}'
```

Expected: `data: true`, and a second AprilTag appears at `(5, 1)`.
This service is the Gazebo side of what the `mrs_drone_spawner` will
wrap in Chapter 7.

## What can go wrong

### Tag renders as flat grey

The sensors plugin is using OGRE1. Make sure your world's
`gz-sim-sensors-system` plugin block includes
`<render_engine>ogre2</render_engine>`. If the **GUI** renders grey
but image sensors render fine, the GUI is using OGRE1 — edit your
`gui.config` so `<plugin filename="MinimalScene">` contains
`<engine>ogre2</engine>`.

### `ignoring [model://...] — model not found`

`GZ_SIM_RESOURCE_PATH` does not point to the parent of your
`apriltag_36h11_id0/` directory. Run `echo $GZ_SIM_RESOURCE_PATH` in
the same shell you launched Gazebo from (Gazebo only sees what that
shell's environment had).

### AprilTag z-fights with the ground

You placed the tag at `z = 0`. Raise it to `z = 0.001` or `0.005`.
SDF `<pose>` sets the link origin; the box extends symmetrically
from there, so a 1 mm tall box at `z = 0` is half below the ground
plane.

### Gazebo opens with a different layout every time

You are editing the file the GUI writes on exit, which is also
`~/.gz/sim/8/gui.config`. Gazebo overwrites it when you close the
window — your custom tweaks are gone. Keep the canonical version
under version control in your repo (as
`$MRS_SIM/tmux/apriltag_landing/gz_gui.config`) and copy it over
before launch. See the tmuxinator `pre_window` in Chapter 14.

### `gz sim` complains `Unable to load library [libgz-sim-sensors-system]`

Your `$LD_LIBRARY_PATH` is missing the Gazebo plugin path. The usual
cause: you sourced a ROS workspace in a shell that had not sourced
`/opt/ros/jazzy/setup.bash` first, and colcon's path munging
displaced the Gazebo paths. Open a fresh terminal and source
`/opt/ros/jazzy/setup.bash` first, then your workspace.

## Checkpoint

```
apriltag_landing/
├── models/
│   └── apriltag_36h11_id0/
│       ├── model.config
│       ├── model.sdf
│       └── materials/textures/albedo.png
└── worlds/
    └── apriltag.sdf
```

You can:

- Launch Gazebo with a custom world.
- Write an SDF model with a PBR material.
- Place models in a world at specific poses.
- Distinguish the server's render engine from the GUI's.
- Spawn a model into a running world via the create service.

In Chapter 6 we wire Gazebo's internal topics to ROS 2 with
`ros_gz_bridge` so your C++ code can subscribe to sim time, images, and
odometry.
