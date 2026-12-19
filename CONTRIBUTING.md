Any contribution that you make to this repository will
be under the GNU General Public License, as dictated by that
[license](https://opensource.org/licenses/GPL-3.0).

# Contributing to inmoov_urdf

The [Lucy Robotics contributing guide](https://github.com/Lucy-Robotics/.github/blob/master/CONTRIBUTING.md) covers work packages (OpenProject), branches, commits, pull requests and reviews. This page adds what is specific to this package.

## Setup

You need ROS 2 Jazzy (Ubuntu 24.04) and a [lucy_ws](https://github.com/Lucy-Robotics/lucy_ws) checkout with this repository and `lucy_ros_packages` in `src/`. From the workspace root:

```sh
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y --skip-keys=lucy_control_supervisor
colcon build --symlink-install --packages-up-to inmoov_urdf lucy_config_generator --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
```

## Checks

Run what CI runs before you push:

```sh
colcon test --packages-select inmoov_urdf --event-handlers console_direct+
colcon test-result --verbose
```

`.lucy/checks.json` holds a quicker subset for tools: pytest and actionlint.

## Robot safety

Test with the joint preview or in Gazebo. A change that can move the robot (joint limits, directions, pins) says so in its pull request.

See the [developer guide](docs/DEVELOPER.md) and the [Code of Conduct](CODE_OF_CONDUCT.md).
