"""Pair MPC with the selected robot description and controller command authority."""
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import xacro


def _planner(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    robot = value("robot_model")
    arm = value("arm_name")
    profile = value("mpc_contract_profile")
    coupled = (robot, arm, profile) == ("spot", "kinova", "spot_kinova_v1")
    if arm and not coupled:
        raise ValueError("Paired MPC does not support an arm; arm/payload control needs a qualified model and controller contract")
    if profile and not coupled:
        raise ValueError("The coupled MPC profile requires the Spot+Kinova model")

    temporary = TemporaryDirectory(prefix="wolf_planner_model_")
    try:
        model = value("urdf_file")
        if not model:
            share = Path(get_package_share_directory(robot + "_description"))
            document = xacro.process_file(
                str(share / "robots" / (robot + ".urdf.xacro")),
                mappings={
                    "robot_name": value("robot_name"), "sensors": value("sensors"),
                    "period": value("period"), "arm_name": arm,
                    "floating_base_link": "false", "gazebo": "false",
                },
            ).toxml()
            root = ET.fromstring(document)
            if (root.find("gazebo") is not None or root.find("ros2_control") is not None
                    or root.find("joint[@type='floating']") is not None):
                raise ValueError("The planner export must contain the physical model without simulator extensions or a floating root")
            if coupled:
                # The numerical collision model is generated in a temporary directory.
                for mesh in root.iter("mesh"):
                    uri = mesh.get("filename", "")
                    if uri.startswith("package://"):
                        package, _, asset = uri.removeprefix("package://").partition("/")
                        mesh.set("filename", str(Path(get_package_share_directory(package)) / asset))
                document = ET.tostring(root, encoding="unicode")
            model = str(Path(temporary.name) / (robot + ".urdf"))
            Path(model).write_text(document, encoding="utf-8")

        planner_share = Path(get_package_share_directory("wolf_planner"))
        arguments = {name: value(name) for name in (
            "robot_name", "robot_model", "config_package", "config_directory",
            "planner_type", "autostart", "params_file", "task_file",
            "reference_file", "gait_file", "use_sim_time",
        )}
        arguments.update({
            "urdf_file": model, "planning_frame": "world", "rviz": "false",
            "allow_goal_commands": "false", "velocity_gait": "trot", "idle_gait": "stance",
        })
        include = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(planner_share / "launch" / "launch_planner.launch.py")),
            launch_arguments=arguments.items(),
        )
    except Exception:
        temporary.cleanup()
        raise

    def cleanup(_context):
        temporary.cleanup()
        return []

    return [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])), include]


def generate_launch_description():
    arguments = {
        "robot_name": ("", "Controller namespace"),
        "robot_model": ("spot", "Robot description package prefix"),
        "sensors": ("false", "Use the same physical sensor payload as the controller"),
        "period": ("0.001", "Use the controller description period"),
        "arm_name": ("", "Optional physical arm model"),
        "mpc_contract_profile": ("", "Opt-in versioned planner/controller model profile"),
        "config_package": ("wolf_planner", "Package owning the MPC configuration"),
        "config_directory": ("", "Package-relative MPC configuration directory"),
        "planner_type": ("default", "MPC plugin: default or adaptive"),
        "autostart": ("false", "Request guarded MPC after operator stand-up; never performs stand-up"),
        "params_file": ("", "Additional planner ROS 2 parameters, applied last"),
        "urdf_file": ("", "Explicit model override; empty exports the controller's robot description"),
        "task_file": ("", "Explicit task.info override"),
        "reference_file": ("", "Explicit reference.info override"),
        "gait_file": ("", "Explicit gait.info override"),
        "use_sim_time": ("true", "Use the same clock as the controller"),
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=description)
          for name, (default, description) in arguments.items()],
        OpaqueFunction(function=_planner),
    ])
