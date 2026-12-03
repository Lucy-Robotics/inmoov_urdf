# Developer guide — `inmoov_urdf`

ROS 2 **Jazzy** (Ubuntu 24.04). For contributors who change URDF/xacro, meshes, RViz config, hardware YAML, or the robot manifest. Bringup, hardware plugin, and cameras live in **`lucy_ros_packages`** ([Lucy-Robotics/lucy_ros_packages](https://github.com/Lucy-Robotics/lucy_ros_packages) → `docs/DEVELOPER.md`).

---

## 1. Role of this package

| Concern | Lives in |
|---------|----------|
| Robot description (xacro, meshes, materials, joint limits, collisions) | `description/` |
| ros2_control hardware interfaces (real / sim / mock) | generated in `~/.cache/lucy/robots/inmoov_urdf/generated/` |
| Gazebo (gz-sim) physics tuning | `description/gazebo/inmoov_gazebo_physics.xacro` (plugin, sensors and bridge map are generated in `~/.cache/lucy`) |
| Robot definition (boards, actuators, sensors, no physical limits) | `config/robot_definition.yaml`; active preset `~/.local/share/lucy/robots/inmoov_urdf/hardware/active.yaml`, see [hardware_mapping.md](hardware_mapping.md) |
| Controller parameters | generated in `~/.cache/lucy/robots/inmoov_urdf/generated/controllers.yaml` |
| RViz saved layout | `config/inmoov_rviz.rviz` |
| Launches (RViz, gz-sim, control, preview) | `lucy_robot_bringup` (generic), driven by `config/robot.yaml` |
| Lineage / archive | `archive/` (original InMoov-i1 STL set + URDF + PDF — not loaded at runtime) |

For InMoov-i2 head/expression actuators not present in the i1 URDF, see [inmoov_i2.md](inmoov_i2.md).

---

## 2. Layout

```text
inmoov_urdf/
├── package.xml / CMakeLists.txt
├── docs/                         # this file, hardware_mapping.md, inmoov_i2.md
├── scripts/                      # inject_collisions.py, autocalibrate_joint_limits.py, scale_xacro_origins.py
├── config/                       # robot.yaml (manifest), robot_definition.yaml, RViz config
├── description/
│   ├── urdf/inmoov.urdf.xacro         # hardware entry
│   ├── urdf/inmoov.gazebo.urdf.xacro  # Gazebo entry
│   ├── urdf/inmoov_common.xacro       # shared by both entries
│   ├── robot_description/
│   │   ├── urdf/properties.xacro          # model_scale (single source of truth)
│   │   ├── urdf/robot_description.urdf.xacro
│   │   └── meshes/dae/                    # 290 Collada meshes, every <visual> + <collision> uses one
│   └── gazebo/                   # sim-only physics overrides
├── worlds/default.sdf            # named in config/robot.yaml
├── test/                         # pytest suite (run via colcon test)
└── archive/                      # original InMoov assets (lineage; not installed for runtime)
```

---

## 3. Build and install

`CMakeLists.txt` installs `config/`, `description/`, `docs/`, `worlds/` to `share/inmoov_urdf/` and builds the `mock_sensor` Gazebo plugin into `lib/mock_sensor`. The package holds no launch code: `config/robot.yaml` names the hardware entry (`urdf`), the Gazebo entry (`gazebo_urdf`), `base_path`, the bridge, the RViz config and the Gazebo spawn settings (world, entity `lucy`, `plugin_dirs: [lib/mock_sensor]`). `lucy_bringup`, `lucy_robot_bringup` and `lucy_config_pipeline` all read it.

```bash
colcon build --symlink-install --packages-select inmoov_urdf lucy_ros2_control
source install/setup.bash
```

`--symlink-install` makes edits to `description/`, `config/`, and `scripts/` effective on the next `ros2 launch`. Rebuild only after changes to `CMakeLists.txt`, `package.xml`, `test/`, or files outside the installed directories.

No `package.xml` dependency on `lucy_ros2_control` (would cycle: `lucy_ros2_control` depends on this URDF). Keep both packages in the same workspace; combo launches still need `lucy_ros2_control` at runtime.

---

## 4. Launch files

All launches live in `lucy_robot_bringup` and take `robot_package:=inmoov_urdf`.

| Launch | What it starts | Typical use |
|--------|----------------|-------------|
| `control.launch.py` | `lucy_control_supervisor` → `robot_state_publisher` + `ros2_control_node` + controller spawners. **Real hardware path** (or `use_mock_hardware:=true`). | Bench / Lucy bringup without the panel. |
| `gazebo.launch.py` | `gz sim`, `/clock` + camera bridges, `create` to spawn the robot, `gz_ros2_control` plugin path, controller spawners. | Standalone Gazebo session. |
| `joint_preview.launch.py` | `robot_state_publisher` + `joint_state_publisher_gui` + RViz. | Sweep URDF `<limit>` values with sliders, validate collisions visually. |
| `rviz.launch.py` | RViz2 only. Forwarded by `lucy_bringup` when `rviz:=true`. | Already covered by full bringup. |
| `rviz_standalone.launch.py` | RViz2 only. | Second-terminal view when another stack publishes `/robot_description` + `/joint_states`. |

Common arguments are listed in the root [README.md](../README.md#quick-launches). `joint_preview.launch.py jsp_gui:=false` is the hand-off used by `autocalibrate_joint_limits.py --view rviz`.

---

## 5. Xacro architecture

Two entry points share `description/urdf/inmoov_common.xacro` (properties + body):

- `inmoov.urdf.xacro` (hardware): with `ros2_control_dir:=<cache>`, includes `$(arg ros2_control_dir)/$(arg ros2_control_file)` (`LucySystemHardware`, real or mock).
- `inmoov.gazebo.urdf.xacro` (Gazebo): sets `anchor_mass`/`anchor_inertia` for a heavy stand, includes `gazebo/inmoov_gazebo_physics.xacro`, and with `ros2_control_dir:=<cache>` the generated `$(arg ros2_control_dir)/gazebo.xacro` (`gz_ros2_control`).
- `ros2_control_dir:=` empty (default): bare description, no `<ros2_control>` (joint preview, tests).

```xml
<!-- inmoov.gazebo.urdf.xacro -->
<xacro:property name="anchor_mass" value="10000"/>
<xacro:property name="anchor_inertia" value="100"/>
<xacro:include filename="inmoov_common.xacro"/>
<xacro:include filename="../gazebo/inmoov_gazebo_physics.xacro"/>
<xacro:if value="${ros2_control_dir != ''}">
  <xacro:include filename="$(arg ros2_control_dir)/gazebo.xacro"/>
</xacro:if>
```

`robot_description.urdf.xacro` defaults `anchor_mass` to `0.001`, so the hardware description keeps a light stand.

| File | Responsibility |
|------|---------------|
| `robot_description/urdf/properties.xacro` | `model_scale` xacro property — the **single** length-scale knob. Multiplies every joint/visual/collision `<origin xyz>` and primitive size in the body URDF. |
| `robot_description/urdf/robot_description.urdf.xacro` | Links, joints, visuals (`<mesh>`), collisions (`<mesh>` or primitive), inertias, named `<material>` definitions, and `<material name="…"/>` refs on visuals. |
| `robot_description/meshes/dae/*.dae` | Collada meshes — used by **all three renderers** as the visual mesh (Gazebo also as the source of `<diffuse>` colour for mesh visuals, see §6). |
| `<cache>/inmoov_ros2_control.xacro` | `<ros2_control>` block: selects `gz_ros2_control/GazeboSimSystem` (Gazebo) or `lucy_ros2_control/LucySystemHardware` (real + mock — `publish_actuators:=false` toggles the micro-ROS publisher off in mock). Each `<command_interface name="position">` carries `<param name="min/max">` from the URDF `<limit>`; `LucySystemHardware` clamps to that envelope. The stock `gz_ros2_control` plugin in this workspace does **not** apply the clamp. |
| `<cache>/gazebo.xacro` | gz-sim only — **generated by `lucy_config_generator`**. Declares the `gz_ros2_control` system plugin (so `controller_manager` runs inside Gazebo) plus the simulated camera sensors. Replaces the old hand-written `inmoov_gz_ros2_control.xacro`. |
| `<cache>/gazebo_bridge.yaml` | gz-sim only, **generated** `ros_gz_bridge` config mapping gz topics to ROS topics (clock, camera images, sensor arrays). `lucy_robot_bringup`'s `gazebo.launch.py` republishes the raw camera topics into the compressed topics declared under `cameras:` in `active.yaml`. |
| `gazebo/inmoov_gazebo_physics.xacro` | gz-sim only — `<static>` on the stand, body/hand friction (`mu1/mu2`), contact stiffness (`kp/kd`), `self_collide` flags. **No colours** (see §6). |

`<cache>` is `~/.cache/lucy/robots/inmoov_urdf/generated/`. Launches regenerate it from `active.yaml` when needed (`ensure_generated`), so deleting it is always safe. Editing joint names or interfaces means editing the URDF and `config/robot_definition.yaml` together; the hardware → ros2_control generation lives in `lucy_config_generator`.

---

## 6. Editing the URDF

### 6.1 `model_scale`

Single number in `description/robot_description/urdf/properties.xacro`. Current `0.1196` targets a measured crown height of 1.80 m. Every position and primitive size in the body URDF is multiplied by it; **never** scale individual visuals — change this value instead. Mesh `<mesh scale="…">` is left at `1 1 1` so the committed DAE files are never re-exported.

### 6.2 Adding / removing a link or joint

1. Edit `robot_description.urdf.xacro`. Wrap every new `<origin xyz="…">` and primitive size in `${model_scale * N}`. Use `scripts/scale_xacro_origins.py` for bulk maintenance (one-shot regex; review the diff).
2. If the visual has a mesh, also write a paired `<collision>` (same origin + mesh) — or run `scripts/inject_collisions.py` to do it for you (idempotent; see §7.1).
3. Pick or define a `<material name="Material.NNN">` and reference it on the new `<visual>` so RViz / LCP get a colour.
4. Add the actuator to `config/robot_definition.yaml` if the new joint is actuated. The next launch reseeds `active.yaml` (the old one goes to `backups/`) and regenerates the cache; re-enter its limits in the control panel.
5. Validate: `colcon test --packages-select inmoov_urdf` (xacro smoke + collisions present + joint limits) and `joint_preview.launch.py`.

### 6.3 Replacing a mesh

Drop the new `.dae` into `description/robot_description/meshes/dae/` and point the existing `<mesh filename="${mesh_dir}/…dae"/>` at it. Keep `mesh scale="${model_scale*1} …"` — the file scale stays uniform with `model_scale`.

Pitfalls to avoid (seen in past Gazebo crashes):

- DAEs containing **`<lines>` primitives** with zero normals make gz-sim segfault in DARTsim. Strip `<lines>` blocks before committing or refuse line-only meshes.
- Unreferenced DAEs are not picked up by anything but bloat the install; clean up orphans after edits.

### 6.4 Materials and how each viewer reads them

The same model is rendered by three things; they do **not** use the same colour source:

| Viewer | Colour source | Notes |
|--------|---------------|-------|
| **RViz** | URDF `<material name="X"><color rgba="…"/></material>` referenced on the visual. | Single colour per visual. |
| **LCP** (Three.js, TEXTURE on) | Embedded Collada `<effect>` / `<diffuse>` inside each `.dae`, per submesh. | Multiple sub-materials per DAE are honoured. |
| **Gazebo (gz-sim)** | Embedded Collada `<diffuse>` of mesh visuals — URDF `<material>` is **ignored** for mesh `<visual>`. | Mirrors LCP by construction. |

Practical consequences:

- Changing only the URDF `<material>` changes RViz, **not** Gazebo or LCP.
- A DAE with default-black `<diffuse>` will show black in Gazebo even if RViz looks right.
- Adding per-visual `<gazebo reference="LINK"><visual name="…"><material>…</material></visual></gazebo>` overrides is brittle in gz-sim 6 (named-vs-anonymous mismatches silently no-op). The supported lever is **the DAE itself**.
- Keep the three views consistent by either re-exporting the DAE with the desired diffuse, or by editing the URDF material **and** rewriting the `<diffuse>` entries in the DAE in lockstep.

### 6.5 Joint limits

Limits are per-joint, in radians, on the `<limit lower="…" upper="…"/>` of each actuated joint in `robot_description.urdf.xacro`. They are **decoupled** from the hardware mapping (`active.yaml`): the hardware mapping handles servo↔URDF conversion (`offset_deg`, `direction`, `scale` — see [hardware_mapping.md](hardware_mapping.md)).

`lucy_config_generator` copies the `<limit lower upper>` of every actuated joint into the `<command_interface name="position">` block of the regenerated `inmoov_ros2_control.xacro` as `<param name="min/max"/>` (radians). At runtime, `LucySystemHardware` clamps `hw_commands_` to that envelope before the actuator mapping. Stock `gz_ros2_control` does **not** apply this clamp; rely on URDF `<limit>` enforcement coming from the spawned model when running in Gazebo.

Two complementary routes — see §7.

---

## 7. Calibration workflow

Two independent concerns: **collisions** (rarely revisited once correct) and **joint limits** (per joint, by hand or by auto-sweep against collisions).

### 7.1 Collisions

Strategy is **all-mesh, per-visual**: every `<visual><mesh/>` in every link gets a paired `<collision>` reusing the same origin + mesh. Multi-mesh body links (`torso_y_link` with ~80 sub-DAEs) collide as the full visual hull. Hand-authored primitives on root frames (`base_node`, `stand_link`) are preserved.

Workflow:

1. **Manual edit** — hand-author `<collision>` blocks in `robot_description.urdf.xacro`, mirroring the matching `<visual>` origin + mesh filename, or use a primitive (`<box>`, `<cylinder>`, `<sphere>`) when a mesh is overkill. Wrap dimensions in `${model_scale * N}`.
2. **Auto-injection** (idempotent; collision names derive from each visual's `name=`):
   ```bash
   python3 src/inmoov_urdf/scripts/inject_collisions.py \
     src/inmoov_urdf/description/robot_description/urdf/robot_description.urdf.xacro
   ```
   The script also bumps placeholder near-zero inertias to `mass=0.15` so dynamic sims don't blow up.
3. **Visual check**:
   ```bash
   ros2 launch lucy_robot_bringup joint_preview.launch.py robot_package:=inmoov_urdf
   ```
   The default RViz config has two `RobotModel` displays — opaque visual + translucent collision overlay. Toggle the visual off to see only collisions (what PyBullet / Gazebo will see); raise alpha for clarity. Drive joints with the sliders and look for:
   - collisions that don't hug the mesh (DAE artefact),
   - non-adjacent links interpenetrating at neutral pose (auto-cal will skip those joint pairs),
   - missing collisions on links you care about.

### 7.2 Joint limits — by hand (preferred for actuator end-stops)

1. Power off the motors, back-drive the real joint to each mechanical extreme.
2. Read off the URDF angle (mind the joint-axis sign).
3. Edit the matching `<limit lower="…" upper="…"/>` in `robot_description.urdf.xacro`. Add a trailing `<!-- = X deg .. Y deg -->` comment for readability.
4. Reload:
   ```bash
   # Quick slider preview
   ros2 launch lucy_robot_bringup joint_preview.launch.py robot_package:=inmoov_urdf
   # OR in a running stack, without relaunching
   ros2 service call /lucy_control/restart std_srvs/srv/Trigger {}
   ```

### 7.3 Joint limits — auto-cal (collision-bound envelope)

`scripts/autocalibrate_joint_limits.py` expands xacro, loads the URDF in PyBullet (`URDF_USE_SELF_COLLISION | EXCLUDE_PARENT`), holds every joint at zero, sweeps each actuated joint up and down in fixed-degree increments, and records the first self-collision angle minus a safety margin (default 5°). It streams `/joint_states` so you watch the sweep live in your existing RViz layout.

```bash
# Terminal 1 — RViz only (no slider GUI fighting the publisher)
ros2 launch lucy_robot_bringup joint_preview.launch.py robot_package:=inmoov_urdf jsp_gui:=false

# Terminal 2 — drive /joint_states from the sweep
python3 src/inmoov_urdf/scripts/autocalibrate_joint_limits.py --view rviz --rate-hz 60

# Focus on a single chain while debugging (repeat --joint, others held at zero)
python3 src/inmoov_urdf/scripts/autocalibrate_joint_limits.py \
  --view rviz --rate-hz 30 --joint left_shoulder_y --joint left_shoulder_x

# Write the result back into the URDF instead of dry-run
python3 src/inmoov_urdf/scripts/autocalibrate_joint_limits.py --apply
```

Flags:

- `--view {gui,rviz}` — PyBullet native window vs `/joint_states` publisher.
- `--rate-hz` — `/joint_states` publish rate (RViz only).
- `--joint <urdf_joint>` — repeatable, isolates one axis (everything else held at zero).
- `--step-deg`, `--margin-deg` — sweep granularity / safety margin.
- `--apply` — write the limits back to `robot_description.urdf.xacro`.

PyBullet ships in the `lucy_ros2:jazzy` image via `Dockerfile.jazzy`; for host-side runs, see `scripts/requirements.txt`.

Treat the result as an **upper bound on the kinematic envelope**, not the real end-stop. Override by hand for mechanical stops the URDF can't model (cable tension, gear stops), important poses outside the per-axis sweep from neutral, and finger meshes that overlap at the bind pose.

**Baseline-contact masking.** With the all-mesh strategy, adjacent sub-meshes overlap by construction (torso-y/torso-z, shoulders ↔ upper arm, …). The script captures every link pair already in contact at neutral pose and ignores them — only **new** contacts caused by the joint motion stop the sweep.

### 7.4 Integrated check (Gazebo + RViz)

After hand or auto-calibration, validate in the full stack:

```bash
# Mock-hardware path (LucySystemHardware with publish_actuators:=false; no Gazebo, no real motors)
ros2 launch lucy_bringup lucy.launch.py rviz:=true

# Headless Gazebo (server-only with EGL rendering — camera sensors keep producing frames)
ros2 launch lucy_bringup lucy.launch.py mode:=sim headless:=true

# Gazebo with GUI + RViz (X11 required)
ros2 launch lucy_bringup lucy.launch.py mode:=sim rviz:=true
```

Hot-reload after editing the URDF:

```bash
ros2 service call /lucy_control/restart std_srvs/srv/Trigger {}
```

This restarts `robot_state_publisher` + `ros2_control` with the new URDF. **Caveat**: when the ros2_control topology changes (joints added/removed, hardware system swapped), Gazebo must be **relaunched** — `gz_ros2_control` loads once at world spawn and does not re-read.

---

## 8. Scripts

| Script | Purpose | Idempotent |
|--------|---------|------------|
| `scripts/inject_collisions.py` | Inject paired `<collision>` for every `<visual><mesh/>`. Bumps zero-mass inertials to `mass=0.15`. | Yes — collision names derive from visual names. |
| `scripts/autocalibrate_joint_limits.py` | Self-collision-bound joint-limit sweep in PyBullet. Optional `--apply` to write back. | `--apply` overwrites previous auto-cal values; manual values can be re-applied on top. |
| `scripts/scale_xacro_origins.py` | One-shot maintenance: wrap raw `xyz` / primitive sizes with `${model_scale * N}`. | No — run once per migration; check the diff carefully. |

`scripts/requirements.txt` is for host-side PyBullet runs only; CI / Docker image installs it via `Dockerfile.jazzy`.

---

## 9. Hardware mapping (pointer)

`config/robot_definition.yaml` describes the robot: boards, actuators, sensors, pins, servo types, with no physical limits. On first launch it seeds `~/.local/share/lucy/robots/inmoov_urdf/hardware/active.yaml`, the **single source of truth** for this robot, where the control panel writes the physical limits (`offset`, `limit_min`, `limit_max`, `default`). The schema, semantics, and validation rules live in [hardware_mapping.md](hardware_mapping.md).

Named presets under `hardware/configs/` are snapshots. The `meta:` block of `active.yaml` records which preset is active and whether it was flashed.

For InMoov-i2 head extension, see [inmoov_i2.md](inmoov_i2.md).

---

## 10. Tests

```bash
colcon build --symlink-install --packages-select inmoov_urdf lucy_ros2_control \
  --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select inmoov_urdf --event-handlers console_direct+
colcon test-result --verbose
```

| Test | What it checks |
|------|----------------|
| `test_xacro_smoke.py` | Both entries expand bare and with the generated cache; only the Gazebo entry has `gz_ros2_control`, the world anchor and the heavy stand. |
| `test_joint_limits.py` | Every actuated joint has a `<limit>` and limits are within plausible ranges. |
| `test_collisions_present.py` | Every `<visual><mesh/>` has a matching `<collision>` (auto-injection invariant). |
| `test_inject_collisions.py` | `inject_collisions.py` round-trip is idempotent. |
| `test_scale_xacro_origins.py` | `scale_xacro_origins.py` regex covers all the patterns it claims to. |
| `test_hardware_yaml.py` | `robot_definition.yaml` schema, board references, virtual-pin contiguity, no physical limits, etc. |

CI (`.github/workflows/ci.yml`) runs the same tests, then `pytest-cov` for `test/` only, and uploads Cobertura XML + HTML to Codecov (flag `inmoov_urdf`) when `CODECOV_TOKEN` is set. Triggers: PRs and pushes to `main` / `master` / `dev`.

---

## 11. RViz

- Layout: `config/inmoov_rviz.rviz` — opaque `RobotModel (Visual)` + translucent `RobotModel (Collision)` overlay. Pin RViz version expectations in release notes if the file breaks across upgrades.
- TF chain: `joint_state_broadcaster` → `/joint_states` → `robot_state_publisher` → TF → `RobotModel`.

---

## 12. Extension checklist

1. **New link / joint / mesh** — update the xacro, run `inject_collisions.py`, run the test suite. Pick or define a `<material>` (RViz colour).
2. **New ros2_control joint** — add it to the URDF and `config/robot_definition.yaml`; the ros2_control xacro, controllers and firmware config are generated.
3. **New launch setting**: add it to `config/robot.yaml` if `lucy_robot_bringup` reads it, else to `lucy_robot_bringup` itself; document it in this file and the root README.
4. **New mesh** — verify it has triangle geometry (no `<lines>`-only) and reasonable `<diffuse>` for Gazebo.
5. **Licensing** — InMoov-derived assets keep their CC BY-NC 4.0 attribution; add new sources to the package `LICENSE` / `ATTRIBUTION.md` notes.

---

## 13. Contributing

The root `CONTRIBUTING.md` carries the GPL-3.0 "contributing" wording expected by `ament_copyright`; `LICENSE` is at the root.

- Open issues and merge requests on the host for this repository.
- Match ROS 2 / ament style; run `colcon test --packages-select inmoov_urdf` before submitting.
- Update this guide or the root `README.md` whenever the layout or workflow changes.

See `CODE_OF_CONDUCT.md` at the repository root.
