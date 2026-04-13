# Chapter 11 — The Camera Model

## Goal

Go from pixels to metric coordinates and back. By the end you can
read `sensor_msgs/CameraInfo`, project a 3D point to pixels, and
unproject a pixel + known depth to 3D — all in C++.

## What you will understand by the end

- The pinhole camera model: `fx`, `fy`, `cx`, `cy`.
- Distortion coefficients — what they are and when to ignore them.
- `CameraInfo.k` (3×3) vs `CameraInfo.p` (3×4) and the difference.
- The optical frame convention (revisited from Chapter 4).
- Why, for a downward camera at known altitude, you don't need
  solvePnP to locate a planar target.

## Theory

### The pinhole model

A pinhole camera projects a 3D point in the **camera-optical frame**
to a 2D pixel via:

```
 u = fx * (X/Z) + cx
 v = fy * (Y/Z) + cy
```

Where:

- `(X, Y, Z)` is the point in camera-optical coordinates: `X` right,
  `Y` down, `Z` forward (into the scene).
- `(u, v)` is the pixel: `u` right, `v` down.
- `fx, fy` are the focal lengths in pixels.
- `cx, cy` are the image principal point (typically near image
  center).

The four values `(fx, fy, cx, cy)` are the camera's **intrinsics**.

### The K matrix

A convenient packing of the intrinsics:

```
K = [fx   0   cx]
    [ 0  fy   cy]
    [ 0   0    1]
```

`sensor_msgs/CameraInfo.k` is a length-9 array storing `K` row-major.

### Distortion

Real lenses bend light slightly non-linearly: straight lines near the
image edges curve inward (barrel) or outward (pincushion). The
`CameraInfo` message reports this with a **distortion model** and a
**coefficient array** `d`.

For the Bluefox-down in simulation:

```
distortion_model: plumb_bob
d: [0.0, 0.0, 0.0, 0.0, 0.0]
```

Zero coefficients. The simulated camera is undistorted. In this book
we ignore distortion. For real cameras, `cv::undistortPoints` from
OpenCV handles it in one line.

### K vs P

`CameraInfo` carries two matrices:

- **`k`** — the raw intrinsic matrix, for the original (possibly
  distorted) image.
- **`p`** — a 3×4 projection matrix, for the *rectified* image. If
  you use rectified images (as stereo pipelines do), use `p`.

For our purposes — single camera, no rectification — they are
essentially the same and we work with `k`.

### Unprojecting with known depth

The forward projection equations have three unknowns (`X, Y, Z`) and
two equations — you cannot recover a 3D point from a pixel alone.
But if you know any one of `X, Y, Z`, the other two are fixed:

Given pixel `(u, v)` and **known `Z`** (the altitude above the tag,
say):

```
 X = (u - cx) / fx * Z
 Y = (v - cy) / fy * Z
```

This is the shortcut the landing node exploits. For a downward camera
looking at a planar ground, `Z` equals the drone's altitude (read from
odometry). You unproject the tag centroid to get the tag's offset from
the drone in camera-optical coordinates, then transform through TF to
the odom frame.

The alternative — `cv::solvePnP` — uses the tag's four corner
correspondences to solve for the full 6-DOF tag pose. More general
(no known depth needed), but more fragile: near-degenerate geometries
flip sign randomly. For our downward-facing, planar-ground case,
unproject-with-altitude is simpler and more robust.

## What we are building

A C++ utility `unproject_pixel` that:

1. Subscribes to `/uav1/bluefox_down/camera_info` and stores the K
   matrix.
2. Subscribes to `/uav1/estimation_manager/odom_main` and stores the
   current altitude.
3. Accepts a hard-coded pixel `(u, v)` and, every second, unprojects
   it using the current altitude and prints the result.

This is the core math the landing node will use.

## Do this — Step 1: Add dependencies

In `package.xml`:

```xml
<depend>sensor_msgs</depend>
<depend>nav_msgs</depend>
```

In `CMakeLists.txt`:

```cmake
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
```

## Do this — Step 2: Write `unproject_pixel`

Create `src/unproject_pixel.cpp`:

```cpp
#include <chrono>
#include <memory>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <nav_msgs/msg/odometry.hpp>

using namespace std::chrono_literals;

class UnprojectPixel : public rclcpp::Node
{
public:
  UnprojectPixel() : Node("unproject_pixel")
  {
    sub_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        "/uav1/bluefox_down/camera_info", 10,
        [this](sensor_msgs::msg::CameraInfo::SharedPtr m) {
          if (!have_K_) {
            fx_ = m->k[0]; cx_ = m->k[2];
            fy_ = m->k[4]; cy_ = m->k[5];
            have_K_ = true;
            RCLCPP_INFO(this->get_logger(),
                        "got intrinsics: fx=%.2f cx=%.2f fy=%.2f cy=%.2f",
                        fx_, cx_, fy_, cy_);
          }
        });

    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/uav1/estimation_manager/odom_main", 10,
        [this](nav_msgs::msg::Odometry::SharedPtr m) {
          altitude_ = m->pose.pose.position.z;
        });

    timer_ = this->create_wall_timer(
        1s, [this]() { this->unproject(); });
  }

private:
  void unproject()
  {
    if (!have_K_ || !altitude_) {
      RCLCPP_INFO(this->get_logger(), "waiting for intrinsics and odometry…");
      return;
    }

    // Pretend the tag appears at the image center + a small offset.
    double u = cx_ + 40.0;   // 40 pixels right of center
    double v = cy_ + 20.0;   // 20 pixels below center

    double Z = *altitude_;
    double X = (u - cx_) / fx_ * Z;
    double Y = (v - cy_) / fy_ * Z;

    RCLCPP_INFO(this->get_logger(),
                "pixel (%.0f, %.0f) at altitude %.2f m  ->  "
                "camera-optical (%.3f, %.3f, %.3f)",
                u, v, Z, X, Y, Z);
  }

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr      sub_odom_;
  rclcpp::TimerBase::SharedPtr                                  timer_;

  bool have_K_ = false;
  double fx_ = 0, fy_ = 0, cx_ = 0, cy_ = 0;
  std::optional<double> altitude_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<UnprojectPixel>());
  rclcpp::shutdown();
  return 0;
}
```

Reading it:

- Two subscriptions, one timer. Classic ROS node shape.
- `std::optional<double>` for altitude: "unknown until the first odom
  message arrives". The check `if (!altitude_)` handles that.
- The unprojection math: three lines. That is all the landing node
  needs.

Add to `CMakeLists.txt`:

```cmake
add_executable(unproject_pixel src/unproject_pixel.cpp)
ament_target_dependencies(unproject_pixel rclcpp sensor_msgs nav_msgs)

install(TARGETS unproject_pixel DESTINATION lib/${PROJECT_NAME})
```

## Do this — Step 3: Run it

Assuming the simulation is up and the drone has taken off:

```bash
$ colcon build --packages-select apriltag_landing
$ source install/setup.bash
$ ros2 run apriltag_landing unproject_pixel
```

Expected:

```
[INFO] [unproject_pixel]: got intrinsics: fx=216.41 cx=376.00 fy=216.41 cy=240.00
[INFO] [unproject_pixel]: pixel (416, 260) at altitude 1.50 m  ->
       camera-optical (0.277, 0.139, 1.500)
```

Interpret: the pixel is 40 right of center at 1.5 m altitude, so its
camera-optical X coordinate is `40 / 216.41 * 1.5 ≈ 0.277 m`. That
is 28 cm to the right of the optical axis at the ground plane.

## Do this — Step 4: Sanity check — project forward

To verify the math, modify the code to round-trip:

```cpp
// After computing X, Y:
double u_check = fx_ * (X / Z) + cx_;
double v_check = fy_ * (Y / Z) + cy_;
RCLCPP_INFO(this->get_logger(),
            "  projected back: (%.1f, %.1f)", u_check, v_check);
```

Expected: `(416.0, 260.0)`. The round-trip is exact.

## On solvePnP

For completeness: if you want to compute the full 6-DOF tag pose
from the four tag corners (without knowing altitude), you use
`cv::solvePnP`. Rough shape:

```cpp
std::vector<cv::Point3f> obj_pts = {
  { -s/2, -s/2, 0 },  // bottom-left
  {  s/2, -s/2, 0 },  // bottom-right
  {  s/2,  s/2, 0 },  // top-right
  { -s/2,  s/2, 0 },  // top-left
};
std::vector<cv::Point2f> img_pts = { /* tag corners from detector */ };
cv::Mat rvec, tvec;
cv::solvePnP(obj_pts, img_pts, K, D, rvec, tvec);
```

`tvec` is the tag's translation in camera-optical. This is useful
when altitude is unknown, but for a downward camera at known height,
the unprojection shortcut above is simpler and avoids solvePnP's
ambiguity issues with near-planar targets.

Our landing node will use the shortcut.

## What can go wrong

### `fx` and `fy` come out very small (< 1.0)

You indexed the wrong elements of `k`. The K matrix is row-major:
`k[0] = fx`, `k[4] = fy`, `k[2] = cx`, `k[5] = cy`. `k[8] = 1`.

### Unprojected X/Y values look right in magnitude but swapped

You confused the image-to-camera axis convention. Double-check:
camera-optical `X` is along the image row (increasing with `u`);
camera-optical `Y` is along the image column (increasing with `v`);
camera-optical `Z` points into the scene (into the ground, for a
downward camera).

### Altitude is negative

Odometry's z frame is not what you expected. For `gps_garmin`, `z` is
height above takeoff, positive upward. If you use a different
estimator, check its frame convention.

### Values are correct above the tag but wrong off to the side

The shortcut assumes the ground plane is at `Z = altitude` in
camera-optical coordinates — i.e., the camera is looking straight
down. If the drone is tilted (e.g., mid-accelerating), the plane is
tilted relative to the camera, and the unprojection is slightly
wrong. For the descent phase this error is small (drone is near
hover). For aggressive maneuvers, either use TF to transform to a
world-level frame first, or use solvePnP.

## Checkpoint

You can:

- Read the K matrix from a `CameraInfo` message.
- Unproject a pixel + known depth to 3D in the camera-optical frame.
- Explain when to use the shortcut and when to reach for `solvePnP`.

In Chapter 12 we connect these pieces to the AprilTag detector:
`apriltag_ros` reports where the tag is in pixels, and (optionally)
publishes the tag pose as a TF frame — exactly what the landing node
needs.
