"""Check the real Spot URDF and SRDF for both actuator profiles."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro


PACKAGE = Path(__file__).resolve().parents[1]
LEG_JOINTS = [
    f"{leg}_{joint}_joint"
    for leg in ("lf", "lh", "rf", "rh")
    for joint in ("haa", "hfe", "kfe")
]
ARM_JOINTS = [f"kinova_joint_{index}" for index in range(1, 5)]


@pytest.fixture
def description_index(tmp_path, monkeypatch):
    index = tmp_path / "share/ament_index/resource_index/packages"
    index.mkdir(parents=True)
    for manifest in PACKAGE.parent.glob("*/package.xml"):
        name = manifest.parent.name
        (index / name).touch()
        (tmp_path / "share" / name).symlink_to(manifest.parent, target_is_directory=True)
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))


def render(filename, **mappings):
    return ET.fromstring(xacro.process_file(str(PACKAGE / "robots" / filename), mappings=mappings).toxml())


@pytest.mark.parametrize("arm", ["", "kinova"])
def test_control_interfaces_match_physical_and_semantic_model(description_index, arm):
    urdf = render("spot.urdf.xacro", arm_name=arm, gazebo="true", floating_base_link="false")
    wbc = render("spot.urdf.xacro", arm_name=arm, gazebo="false", floating_base_link="true")
    srdf = render(f"spot_{arm}.srdf.xacro" if arm else "spot.srdf.xacro")
    joints = {joint.get("name"): joint for joint in urdf.findall("joint")
              if joint.get("type") in ("continuous", "revolute")}
    expected = LEG_JOINTS + (ARM_JOINTS if arm else [])
    assert set(joints) == set(expected)
    assert wbc.find("ros2_control") is None
    for name in expected:
        assert ET.tostring(joints[name]) == ET.tostring(wbc.find(f"joint[@name='{name}']"))

    systems = urdf.findall("ros2_control")
    assert len(systems) == 1
    assert [sensor.get("name") for sensor in systems[0].findall("sensor")] == ["imu"]
    interfaces = systems[0].findall("joint")
    assert [joint.get("name") for joint in interfaces] == expected
    postures = {
        state.get("name"): {joint.get("name"): float(joint.get("value")) for joint in state.findall("joint")}
        for state in srdf.findall("group_state")
    }
    for posture in postures.values():
        assert set(posture) == set(expected)
        for name, position in posture.items():
            if joints[name].get("type") == "revolute":
                limit = joints[name].find("limit")
                assert float(limit.get("lower")) <= position <= float(limit.get("upper"))

    for joint in interfaces:
        name = joint.get("name")
        limit = joints[name].find("limit")
        effort = float(limit.get("effort"))
        assert effort > 0 and float(limit.get("velocity")) > 0
        assert [item.get("name") for item in joint.findall("command_interface")] == ["effort"]
        assert float(joint.find("command_interface/param[@name='min']").text) == -effort
        assert float(joint.find("command_interface/param[@name='max']").text) == effort
        assert [item.get("name") for item in joint.findall("state_interface")] == ["position", "velocity", "effort"]
        if name in ARM_JOINTS:
            initial = joint.find("state_interface[@name='position']/param[@name='initial_value']")
            assert float(initial.text) == postures["standdown"][name]

    assert {link.get("name") for link in srdf.findall("group[@name='contacts']/link")} == {
        "lf_foot", "lh_foot", "rf_foot", "rh_foot",
    }
    if arm:
        assert urdf.find("link[@name='kinova_end_effector']") is not None
        mount = urdf.find("joint[@name='joint_base_robots']/origin")
        deck = urdf.find("link[@name='base_link']/collision/geometry/box")
        assert float(mount.get("xyz").split()[2]) == float(deck.get("size").split()[2]) / 2
        for mesh in urdf.findall(".//mesh"):
            uri = mesh.get("filename")
            if uri.startswith("package://kinova_description/"):
                package_dir = Path(get_package_share_directory("kinova_description"))
                assert (package_dir / uri.removeprefix("package://kinova_description/")).is_file(), uri


@pytest.mark.parametrize("arm,planner_override,planner", [
    ("", None, True),
    ("kinova", None, False),
    ("", "false", False),
    ("kinova", "true", True),
])
def test_public_launch_defaults_to_paired_planner_only_for_leg_only_spot(arm, planner_override, planner):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.conditions import IfCondition
    from launch.frontend import Parser
    from launch.utilities import perform_substitutions

    parser = Parser()
    launch = ET.parse(PACKAGE / "launch/controller.launch.xml")
    context = LaunchContext()
    context.launch_configurations["arm_name"] = arm
    if planner_override is not None:
        context.launch_configurations["launch_planner"] = planner_override
    default = launch.find("arg[@name='launch_planner']").get("default")
    DeclareLaunchArgument("launch_planner", default_value=parser.parse_substitution(default)).execute(context)
    bringup = launch.find("include")
    for name in ("arm_name", "launch_planner"):
        passed = bringup.find(f"arg[@name='{name}']").get("value")
        assert perform_substitutions(context, parser.parse_substitution(passed)) == context.launch_configurations[name]
    assert IfCondition(parser.parse_substitution("$(var launch_planner)")).evaluate(context) is planner

@pytest.mark.parametrize(("arm", "override", "expected"), [
    ("", None, "[0,0,0]"),
    ("kinova", None, "[0.0,0.0,0.12]"),
    ("kinova", "[1.0,2.0,0.3]", "[1.0,2.0,0.3]"),
])
def test_spot_kinova_defaults_to_clearance_above_the_ground(arm, override, expected):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.frontend import Parser
    from launch.utilities import perform_substitutions

    parser = Parser()
    launch = ET.parse(PACKAGE / "launch/controller.launch.xml")
    context = LaunchContext()
    context.launch_configurations["arm_name"] = arm
    if override is not None:
        context.launch_configurations["initial_xyz"] = override
    default = launch.find("arg[@name='initial_xyz']").get("default")
    DeclareLaunchArgument("initial_xyz", default_value=parser.parse_substitution(default)).execute(context)
    passed = launch.find("include/arg[@name='initial_xyz']").get("value")
    assert perform_substitutions(context, parser.parse_substitution(passed)) == expected
