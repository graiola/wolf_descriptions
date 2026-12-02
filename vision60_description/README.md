# Vision60 description

Vision60 is a normal robot package in `wolf_descriptions`, alongside Spot and
Go1. It owns the robot's geometry, asymmetric leg offsets, inertias, limits,
sensor mounts, semantic postures and controller tuning. Sensor implementations,
LiDAR assets, ROS 2 effort interfaces, model export, description loading and
Gazebo helpers come from `sensors_description` and `wolf_description_utils`.

## Launch the controller and planner together

From a [wolf-setup](https://github.com/graiola/wolf-setup) checkout, build and run
the compiled ROS 2 application image:

```bash
./install.sh
./run_docker.sh --gui -- ros2 launch vision60_description controller.launch.xml
```

The image includes the controller, planner and descriptions selected by the
coordinated public WoLF source revision. Its entrypoint loads the installed
workspace and numerical environment; no host WoLF installation or runtime
workspace compilation is needed. See setup's README for image build options,
offline inputs and the Linux X11 configuration used by `--gui`.

This starts the common Gazebo Harmonic world/spawn path, controller and MPC
planner with one namespace, clock and physical model. `launch_planner:=false`
is the controller-only opt-out. `planner_autostart:=false` leaves mode selection
to the operator; `planner_type:=adaptive` selects the adaptive planner.

Launch never performs stand-up or sends a motion command. The default guarded
MPC autostart waits for operator stand-up, an active controller and fresh valid
references. Only one WoLF core is supported per process; separate controller
managers or namespaces in one Gazebo process do not isolate multiple cores.

When Tactix owns the simulator, spawning and sensor bridges, its compiled Nav2
provider image uses the same launch with those responsibilities disabled. Inside
that managed container, the equivalent ROS command is:

```bash
ros2 launch vision60_description controller.launch.xml robot_name:=vision60 \
  gazebo:=false spawn_robot:=false bridge_sensors:=false robot_description_gazebo:=true
```

The launch's `gazebo` argument controls starting a world. It does not remove
the simulator's required control/IMU model. The shared upload still provides
`gazebo_robot_description/description` without a floating root, and
`robot_description/description` with the controller's floating root.
The planner receives a pure physical model. The robot-state publisher publishes
the complete simulator description on `robot_description`, which is the topic
Tactix uses to spawn the robot; it contains exactly one control system and the
required IMU. `robot_description_gazebo:=false` explicitly selects geometry-only
publication for a different consumer. This option is separate from starting a
world and does not change the planner model or robot-state-publisher frame tree.

`input_device:=none` is the default, so Tactix retains command ownership.
Nav2 publishes `wolf_controller/twist`; manual control publishes
`wolf_controller/priority_twist`. The planner consumes the controller-selected
`wolf_planner/twist` with managed trot/stance selection. It does not introduce
another velocity authority or standalone pose-goal route.

## Model and topic contract

The default `sensors:=true` includes the 1.11 kg LiDAR/camera payload: total
model mass is 49.91 kg. `sensors:=false` produces the 48.8 kg robot while retaining
the required control IMU. The planner uses exactly the controller's selected
payload; disabling simulator content never removes physical sensor links.

Each robot uses namespaced ROS topics with local frame IDs:

| Topic suffix | Frame |
| --- | --- |
| `odom` | `odom` to `base_footprint` |
| `imu/data` | `trunk_imu` |
| `scan` and `scan/points` | `velodyne_mount` |
| `gps/fix` | `base_link` |
| `camera/front/image_raw` and `camera/front/camera_info` | `front_camera_optical_frame` |

TF is published on the robot's `tf` and `tf_static` topics without adding the
ROS namespace to frame IDs. The planner observation/reference frame remains
`world`, as required by the controller's inertial-state contract.

`params/vision60_params.ros2.yaml` is the common bringup's input template.
`controller_params` selects an alternative template or already resolved
configuration; `controller_params_file` names the resolved output used by the
simulator. An external simulator owner must resolve and stage that file before
spawning a model which references it. `params/nav2.yaml` retains robot-specific
navigation data; the consuming navigation provider owns its launch and runtime.

MPC tuning is owned by `wolf_planner/config/robots/vision60`. There is no copied
planner model or Vision60 Python exporter. For direct inspection, use the shared
`wolf_description_utils` export tools with `robot_model:=vision60` or their
`--robot vision60` CLI option. The model accepts `gazebo:=false` to omit simulator
extensions and `floating_base_link:=false` to keep `base_link` as the root.

## Layout and validation

`robots/` contains the URDF/SRDF entrypoints, `urdfs/` contains the repeated leg
geometry and physical accessory mounts, `meshes/` contains the exact referenced
robot asset closure, `params/` contains controller/navigation/bridge data and
`launch/` contains the standard XML entrypoint. See [ASSETS.md](ASSETS.md) for
source attribution and the shared LiDAR texture repair.

Run the source checks in a prepared builder/development container after building
the coordinated workspace with testing enabled. The deployed runtime image
contains installed packages rather than the source and build trees:

```bash
colcon test --packages-select vision60_description sensors_description wolf_description_utils
colcon test-result --verbose
```

Tests expand real xacro, check joint effort/initial-state contracts, payload
masses and asymmetric offsets, validate sensor topics/frames and follow every
OBJ material, MTL texture and DAE image reference. Controller launch tests also
evaluate the real shared includes, create resolved YAML in a fresh directory,
compare simulator/controller/planner physical models and check the external
simulator ownership and controller-only paths. Numerical model checks and live
plant acceptance remain distinct. The supplied dynamics are simulation data;
this package does not add a validated Vision60 hardware interface or arm control.
The Isaac plant path is not qualified by these Gazebo model/launch checks.
