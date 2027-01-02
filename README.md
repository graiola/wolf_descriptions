# WoLF ROS 2 descriptions

Robot descriptions and simulation tools for **ROS 2 Jazzy, Ubuntu 24.04 and
Gazebo Harmonic**. Spot, Go1 and Vision60 use one effort-controlled `ros2_control` system
per quadruped. Shared sensor macros preserve their optical and inertial frame
contracts. Standalone Kinova models are available for geometry visualization.
The optional Spot payload uses the M1N4S200 geometry with effort control.

| Package | Responsibility |
| --- | --- |
| `spot_description` | Spot geometry, inertias, semantic postures and controller parameters |
| `go1_description` | Go1 geometry, inertias, semantic postures and controller parameters |
| `vision60_description` | Vision60 geometry, sensor mounts, semantic postures and controller/navigation tuning |
| `sensors_description` | Reusable ROS 2 / Gazebo Sim sensor descriptions |
| `kinova_description` | Arm geometry and ROS 2 joint/state-publisher display |
| `wolf_description_utils` | Description parameter servers, model export, world preparation and spawning |

Vision60 uses the same shared sensor, control and model-export helpers as the
other quadrupeds. MPC tuning lives in `wolf_planner/config/robots/vision60`;
its navigation parameters remain robot data, while Tactix owns navigation launch.

## Build the image and launch

Use the coordinated [WoLF setup](https://github.com/graiola/wolf-setup) image
build so controller, planner and description revisions agree. Docker images
with compiled code are the deployment artifact; no WoLF Debian package or host
ROS workspace installation is required:

```bash
git clone https://github.com/graiola/wolf-setup.git
cd wolf-setup
./install.sh
./run_docker.sh --gui -- ros2 launch vision60_description controller.launch.xml
# Or:
./run_docker.sh --gui -- ros2 launch spot_description controller.launch.xml
# Or:
./run_docker.sh --gui -- ros2 launch go1_description controller.launch.xml
```

`install.sh` builds `wolf-app:jazzy`. Its entrypoint loads the installed ROS 2
workspace and numerical environment automatically; container startup does not
compile packages. The runner's `--gui` option uses a Linux X11 display; see the
setup README for display access, image selection and prepared offline builds.

Each robot launch starts the controller and MPC planner with the same namespace,
clock and physical model. `launch_planner:=false` is the explicit controller-only
opt-out; use it when selecting setup's `--controller-only` image-build option.
Planner packages are resolved only when enabled, so the smaller image remains
usable without MPC dependencies.

The controller starts in its initial control mode and waits for operator
stand-up. `planner_autostart:=true` requests guarded MPC admission only after
that transition and a valid policy/reference stream. It does not stand the
robot up or send a motion command. Set `planner_autostart:=false` to inspect the
planner while retaining operator mode selection, or `planner_type:=adaptive`
to select the adaptive plugin. `robot_name` and `use_sim_time` apply to both
components. Only one WoLF core is supported per process; namespace separation
inside a single Gazebo process is insufficient for multiple robots.

When an external simulator owns the world, spawning and sensor bridges, select
`gazebo:=false spawn_robot:=false bridge_sensors:=false` on the common bringup
(or the Vision60 entrypoint). Model upload still includes the simulator's
required control/IMU interfaces. `sensor_bridge_config` optionally selects a
robot-owned bridge YAML; Vision60 uses it to preserve its established topics
and local sensor frame IDs. Its TF topics are namespaced while frame IDs stay
local. Spot/Go1 retain their existing frame-prefix defaults.

The repository owns `wolf_description_utils/worlds/empty.sdf`, a flat world
without a separate world-asset dependency. Select another scene with
`world_file:=/absolute/path/world.sdf`. World preparation adds missing Harmonic
systems once, preserves existing system configuration, and keeps the original
world file unchanged. Temporary world files are removed when Gazebo exits.
The supported physics engine is DART; `headless:=true` on the world launch uses
OGRE2 headless rendering. See the upstream
[physics-engine](https://gazebosim.org/api/sim/8/physics.html) and
[headless-rendering](https://gazebosim.org/api/sim/8/headless_rendering.html)
contracts.

`load_global_gazebo_systems` defaults to false on the robot: the world owns
sensor systems. Enable it explicitly only when embedding a robot in an
externally managed world that lacks those systems.

The shared `wolf_description_utils/launch/planner.launch.py` adapter expands
the same robot xacro with the selected `sensors`, namespace and period. It keeps
all physical links, inertias and joint limits while excluding simulation/control
extensions and the controller's floating root. Its temporary URDF is removed at
launch shutdown. The planner consumes the controller-selected velocity with
managed trot/stance selection; standalone pose goals are disabled on this path.
`planner_config_package` and `planner_config_directory` select the owner of the
MPC tuning; their defaults refer to that robot's directory in `wolf_planner`.
`planner_params_file` can supply explicit additional ROS 2 parameters.

## Model and parameter contracts

A new robot package should provide:

- `robots/<robot>.urdf.xacro`, with its own geometry, inertia, joint axes and limits.
- `robots/<robot>.srdf.xacro`, with the base, IMU, leg/contact groups and named
  `standup`/`standdown` postures.
- `params/<robot>_params.ros2.yaml`, containing controller-manager and
  `wolf_controller` ROS 2 parameters.
- A standard `launch/controller.launch.xml` and any additional physical meshes or
  robot-specific mount macros. Sensor implementations remain shared.

Reuse macros for repeated interfaces instead of copying another robot's
physical model. `quadruped_ros2_control` exposes twelve effort commands and the
IMU state in a single system. Its command limits must equal the physical URDF
limits: 50 Nm for Spot, 23.7 Nm for Go1 and 200 Nm for Vision60.
Robot-specific initial joint positions are data passed to the shared hardware
macro and checked against the semantic posture.

The controller needs a floating `world -> base_link` joint for its Euler-base
rigid-body model. The simulator and robot-state publisher require the model
rooted at `base_link`, obtained with `floating_base_link:=false`. The upload
launch exposes both descriptions under distinct parameter-server nodes so one
consumer cannot accidentally receive the other's root representation.

All three quadrupeds accept `gazebo:=false` for a model containing geometry and
frames without Gazebo plugins, simulated sensors or `ros2_control` interfaces.
The physical links, inertias, collisions and joint limits remain identical;
`sensors:=true` still includes the sensor geometry and optical frames. This
option is forwarded by `upload.launch.xml` and selected by the standalone
display. It controls description content, independently of whether a simulator
process is already running.

The checked-in controller parameter files are templates. The controller's
bringup resolves namespace, period, input device, velocity limits and odometry
settings into a separate runtime file. `controller_params_file` must refer to
that resolved file when exporting or spawning a controlled model independently.
It must not point at an unresolved template.

Most tuning belongs in the robot-owned parameter file:

| Parameters | Purpose |
| --- | --- |
| `period`, controller-manager `update_rate` | Control timing; keep these consistent |
| `default_duty_factor`, `default_swing_frequency`, `default_step_height` | Nominal gait timing and clearance |
| `default_contact_threshold`, reflex/recovery settings | Contact estimation and recovery behavior |
| `default_base_linear_velocity_*`, angular velocity, `max_*`/`min_*` | Command and posture limits |
| `estimation_position_type`, `estimation_orientation_type` | Select supported controller estimators |
| `publish_odom_msg`, `publish_odom_tf`, `tf_prefix` | ROS 2 output ownership and frame naming |
| `gains.Kp_leg`, `gains.Kd_leg` | Leg joint impedance gains |
| `gains.<leg>_foot`, `gains.waist`, `gains.com` | Foot, base and center-of-mass tasks |
| `gains.angular_momentum`, postural and regularization settings | Additional whole-body objectives |

The installed controller's parameter declarations are authoritative for accepted
values and defaults. Changes to gains or limits require robot-specific dynamics
and plant validation; a model from another quadruped is not a tuning substitute.

## Inspect, export and spawn

Inspect a quadruped or the retained arm geometry from the setup checkout with:

```bash
./run_docker.sh --gui -- ros2 launch wolf_description_utils standalone.launch.xml robot_model:=spot
./run_docker.sh --gui -- ros2 launch kinova_description display_kinova_robot.launch.py robot_model:=j2n4s300
```

The standalone Spot display accepts `arm_name:=kinova` for geometry review.
The optional Spot controller launch profile includes the M1N4S200 model and
its matching SRDF. In a development image containing this source, launch it with:

```bash
./run_docker.sh --gui -- ros2 launch spot_description controller.launch.xml arm_name:=kinova
```

The same Gazebo system exposes four additional effort commands with position,
velocity and effort state, for 16 actuator joints in total. The arm starts at the
arm coordinates of the semantic stand-down posture. The pedestal sits on
the Spot base's modeled top deck with both collision meshes present.
The fingers are fixed.
The arm payload is off by default. Selecting the arm starts controller-only
WPG unless the coupled profile is requested explicitly. For coupled simulation,
use `arm_name:=kinova mpc_contract_profile:=spot_kinova_v1` with
`planner_type:=default` or `planner_type:=adaptive`. The coupled spawn
preserves the requested base pose while Gazebo sets the semantic leg joints.
After the initial joint positions converge, physics takes over the base and
legs so they can settle before stand-up. The arm stays at its semantic pose
during the normal startup hold. The default coupled spawn height is 0.18 m
and `initial_xyz` can override it.

Run the following export/spawn commands inside an application container
(`./run_docker.sh` opens a shell). Export tools write to the requested directory
without modifying installed package files. Use the runner's
`--workspace /absolute/host/directory` option and an output path under `/workspace`
when exported files must persist after the container exits. Input paths must
also be available inside the container. Additional arguments after `--` are
passed literally to xacro:

```bash
ros2 run wolf_description_utils create_urdf_model.sh \
  --robot spot --destination /tmp/models -- floating_base_link:=false gazebo:=false
ros2 run wolf_description_utils create_gazebo_model.sh \
  --robot go1 --destination /tmp/models \
  -- controller_params_file:=/absolute/path/resolved_controller.yaml
```

`go0` creates a new entity in an existing world from the description parameter
servers; it does not reset or replace an existing entity. For example, after
starting those servers and the world without spawning a robot:

```bash
ros2 run wolf_description_utils go0 --ros-args \
  -p robot_model:=spot -p description:=gazebo_robot_description/description \
  -p semantic_description:=robot_description_semantic/description \
  -p sim_world_name:=empty
```

Description-service requests and Gazebo operations have bounded timeouts. The
semantic stand-down posture is applied through the package's Gazebo joint-reset
system. A missing required reset plugin fails the spawn instead of silently
using an unintended posture.

## Validation

For source development or image maintenance, run these checks in a prepared
builder/development container after building the coordinated source workspace
with testing enabled. The deployed image contains installed packages, without
the source workspace or colcon build tree:

```bash
colcon test --packages-select wolf_description_utils sensors_description spot_description vision60_description
colcon test-result --verbose
```

Tests expand the actual xacro models, check one-system/twelve-joint interfaces
and effort limits, compare simulation and geometry-only physical models,
expand every retained Kinova standalone model, reject unsupported MPC arms, verify
namespaced sensor optical frames, and check idempotent world preparation and
export argument validation. These checks complement native plugin builds and
live Gazebo acceptance; they do not prove locomotion stability or timing. In a
complete workspace, `wolf_controller`'s launch tests also expand the public
robot entrypoints, verify paired defaults and opt-outs, and compare the planner
export against every physical simulation link/joint for both sensor selections.

## Licenses

Model asset attribution and notices are part of their source packages. The
utility and sensor packages declare GNU General Public License v3.0.
Robot and Kinova model terms belong to their respective owners; consult
each package and its original notices. Go1's package manifest does not specify
resolved license terms; do not infer a redistribution license from the other
robot packages.
