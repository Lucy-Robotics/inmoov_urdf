# inmoov_urdf

ROS 2 **Jazzy** (Ubuntu 24.04) package with the **InMoov-derived** robot description used by Lucy: **URDF/xacro**, **DAE meshes**, **ros2_control** blocks, **Gazebo (gz-sim) physics**, an **RViz** layout, and **launch files** for ros2_control + RViz / Gazebo.

The web control panel (rosbridge + `/config/*` services) is **not** started from here — use `lucy_bringup` (`lucy.launch.py`) or `web_ros_api.launch.py` from `lucy_ros_packages`.

> Historical name: `package.xml` is `inmoov_urdf` but the content is the InMoov-style description used by Lucy.

## Repository layout

```text
inmoov_urdf/
├── package.xml              # ROS package: inmoov_urdf
├── CMakeLists.txt           # Installs config/, description/, docs/, worlds/; builds plugins/mock_sensor
├── docs/                    # Developer + hardware docs (see Documentation map)
├── config/
│   ├── robot.yaml               # manifest read by lucy_robot_bringup (entries, bridge, Gazebo spawn)
│   ├── robot_definition.yaml    # boards, actuators, sensors (no physical limits); seeds active.yaml
│   └── inmoov_rviz.rviz         # RViz layout (visual + collision overlay)
├── description/
│   ├── urdf/inmoov.urdf.xacro                    # hardware entry (real / mock)
│   ├── urdf/inmoov.gazebo.urdf.xacro             # Gazebo entry
│   ├── urdf/inmoov_common.xacro                  # shared by both entries
│   ├── robot_description/
│   │   ├── urdf/properties.xacro                 # model_scale
│   │   ├── urdf/robot_description.urdf.xacro     # links, joints, visuals, collisions, materials
│   │   └── meshes/dae/*.dae                      # 290 Collada meshes (visual + collision)
│   └── gazebo/
│       └── inmoov_gazebo_physics.xacro           # static / friction / self_collide (sim only)
├── worlds/default.sdf       # minimal world named in config/robot.yaml
├── scripts/                 # inject_collisions.py, autocalibrate_joint_limits.py, scale_xacro_origins.py
├── test/                    # pytest suite (xacro smoke, YAML, collisions, joint limits)
└── archive/                 # Original InMoov-i1 STL meshes + URDF + PDF (lineage, not runtime)
```

**Per-robot state** lives outside the package: the active preset (single source of truth, limits
entered in the control panel) in `~/.local/share/lucy/robots/inmoov_urdf/hardware/active.yaml`, and the
generated ros2_control xacro, controllers, Gazebo plugin and bridge map in
`~/.cache/lucy/robots/inmoov_urdf/generated/`. Launches regenerate the cache when `active.yaml` changes.

**Install**: `config/`, `description/`, `docs/`, `worlds/` install to `share/inmoov_urdf/`. The package holds no launch code: the generic launches of `lucy_robot_bringup` read `config/robot.yaml` and take `robot_package:=inmoov_urdf`.

## Relationship to `lucy_ros_packages`

| Repo | Role |
|------|------|
| **`inmoov_urdf`** (this) | Canonical robot description, declared by `config/robot.yaml`. |
| **`lucy_ros_packages`** | LUCY bringup (`lucy_bringup`), generic robot launches (`lucy_robot_bringup`), `LucySystemHardware` plugin, cameras, `web_ros_api` (rosbridge + `lucy_config_pipeline`). |

`lucy_ros2_control` consumes this URDF when both packages share `lucy_ws/src/`. **No** `package.xml` dependency on `lucy_ros2_control` (would create a colcon cycle) — keep both packages in the workspace.

## Requirements

ROS 2 Jazzy (Ubuntu 24.04) plus: `xacro`, `ros_gz_sim` (mock_sensor plugin), `lucy_robot_bringup` and `lucy_ros2_control` to launch. The auto-cal script also needs **PyBullet** (already in the `lucy_ros2:jazzy` image, `pip` otherwise).

```bash
rosdep install --from-paths src --ignore-src -r -y
```

For the control panel, also build `lucy_bringup` + `lucy_config_pipeline` (pulled in via `lucy_bringup`'s `package.xml`).

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd lucy_ws
colcon build --symlink-install --packages-select inmoov_urdf lucy_ros2_control
source install/setup.bash
```

`--symlink-install` lets edits to `description/`, `config/`, and `scripts/` be picked up on the next `ros2 launch` without rebuilding. Re-run `colcon build` only after touching `CMakeLists.txt`, `package.xml`, or `test/`.

## Quick launches

```bash
# URDF preview with sliders + RViz (no hardware, no controllers)
ros2 launch lucy_robot_bringup joint_preview.launch.py robot_package:=inmoov_urdf

# Real robot: ros2_control + controllers (RViz in another terminal)
ros2 launch lucy_robot_bringup control.launch.py robot_package:=inmoov_urdf
ros2 launch lucy_robot_bringup rviz_standalone.launch.py robot_package:=inmoov_urdf

# gz-sim + ros2_control
ros2 launch lucy_robot_bringup gazebo.launch.py robot_package:=inmoov_urdf                  # GUI
ros2 launch lucy_robot_bringup gazebo.launch.py robot_package:=inmoov_urdf headless:=true   # server-only, EGL render

# Full stack (rosbridge + web panel) — from lucy_bringup
ros2 launch lucy_bringup lucy.launch.py rviz:=true
ros2 launch lucy_bringup lucy.launch.py mode:=sim
```

Common arguments:

| Launch | Arg | Default | Notes |
|--------|-----|---------|-------|
| `control.launch.py` | `urdf_path`, `base_path`, `controllers_yaml`, `use_mock_hardware` | from `config/robot.yaml` | `use_mock_hardware:=true` keeps `LucySystemHardware` but sets `publish_actuators:=false` so URDF clamping is enforced without micro-ROS publishing. |
| `gazebo.launch.py` | `urdf_path`, `base_path`, `controllers_yaml`, `headless` | `gazebo_urdf` and `gazebo:` of `config/robot.yaml` | `headless:=true` runs `gz sim -s -r --headless-rendering`. |
| `rviz_standalone.launch.py` | `rviz_config`, `use_sim_time` | `config/inmoov_rviz.rviz`, `false` | Use when `/robot_description` + `/joint_states` already exist. |
| `joint_preview.launch.py` | `jsp_gui` | `true` | `false` hides sliders so an external publisher can drive `/joint_states`. |

## Standalone xacro → URDF

Tools that cannot consume xacro (Isaac Sim, offline MoveIt pipelines, the LCP exporter, …):

```bash
ros2 run xacro xacro description/urdf/inmoov.urdf.xacro \
    base_path:=$(pwd)/description \
  | sed 's|file://[^ "]*meshes/dae/\([^"]*\)|meshes/dae/\1|g' \
  > /tmp/robot_description.urdf
```

| Argument | Default | Purpose |
|----------|---------|---------|
| `base_path` | `.` | Parent of `robot_description/`; the xacro appends `/robot_description/meshes/dae`. |
| `use_mock_hardware` | `false` | `true` keeps `LucySystemHardware` but disables the micro-ROS actuator publisher (URDF clamping still runs). |

For Gazebo, expand `description/urdf/inmoov.gazebo.urdf.xacro` instead: it adds the physics tuning, the world anchor and a heavy stand.

`model_scale` is **not** a launch arg — it is a single xacro property in [`description/robot_description/urdf/properties.xacro`](description/robot_description/urdf/properties.xacro) (current value `0.1196`, targets a measured crown height of 1.80 m). The flat URDF is **not** committed; regenerate on demand when needed.

## Tests and CI

```bash
colcon build --symlink-install --packages-select inmoov_urdf lucy_ros2_control \
  --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select inmoov_urdf --event-handlers console_direct+
colcon test-result --verbose
```

Local coverage (needs `python3-pytest-cov`):

```bash
mkdir -p build/coverage_reports build/coverage_html
python3 -m pytest src/inmoov_urdf/test/ \
  --cov=src/inmoov_urdf/scripts --cov=src/inmoov_urdf/test \
  --cov-report=term-missing \
  --cov-report=xml:build/coverage_reports/inmoov_urdf.xml \
  --cov-report=html:build/coverage_html/inmoov_urdf
```

CI: `.github/workflows/ci.yml` builds `inmoov_urdf` + `lucy_ros2_control`, runs `colcon test`, then `pytest-cov`. Cobertura XML + HTML are uploaded to Codecov (flag `inmoov_urdf`) when `CODECOV_TOKEN` is set.

## Documentation map

| Doc | Content |
|-----|---------|
| This file | Package scope, build, launches, integration points |
| [**`docs/DEVELOPER.md`**](docs/DEVELOPER.md) | **Editing the URDF**, calibration workflow (collisions + joint limits), xacro architecture, scripts, extension checklist |
| [`docs/hardware_mapping.md`](docs/hardware_mapping.md) | Schema for `config/robot_definition.yaml` and the active preset (boards, actuators, calibration fields) |
| [`docs/inmoov_i2.md`](docs/inmoov_i2.md) | i1 (current) vs i2 head/expression actuators — YAML appendix |
| `lucy_ros_packages` README | Lucy system bringup, hardware plugin, cameras, web panel |
| `lucy_ws/docs/simulation_and_visualization.md` | Control panel ↔ ROS pipeline and sim-time notes |

## License and assets

- **InMoov-derived** meshes and lineage: see `LICENSE` and attribution (CC BY-NC 4.0, Gael Langevin / InMoov). The original STL set + InMoov.urdf + PDF live under `archive/` for reference.
- **Package code** (xacro, CMake, scripts, plugins): **GPL-3.0** per `package.xml`.

## Maintainer

Lucy Robotics Team — `contact@lucy-robotics.com`.
