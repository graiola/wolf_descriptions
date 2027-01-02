"""Exercise description expansion and world preparation, using the real xacro engine."""
from importlib.machinery import SourceFileLoader
from importlib.util import module_from_spec, spec_from_loader
from pathlib import Path
import os
import subprocess
import xml.etree.ElementTree as ET

import pytest
import xacro
from launch import LaunchContext

ROOT = Path(__file__).resolve().parents[2]
loader = SourceFileLoader("wolf_gz_world", str(ROOT / "wolf_description_utils/scripts/ros2/gz_world"))
WORLD = module_from_spec(spec_from_loader(loader.name, loader))
loader.exec_module(WORLD)

planner_loader = SourceFileLoader("wolf_description_planner", str(ROOT / "wolf_description_utils/launch/planner.launch.py"))
PLANNER = module_from_spec(spec_from_loader(planner_loader.name, planner_loader))
planner_loader.exec_module(PLANNER)


@pytest.fixture
def description_index(tmp_path, monkeypatch):
    # Build a real ament package index over source packages, without running colcon.
    index = tmp_path / "share/ament_index/resource_index/packages"
    index.mkdir(parents=True)
    for package in ROOT.glob("*/package.xml"):
        name = package.parent.name
        (index / name).touch()
        (tmp_path / "share" / name).symlink_to(package.parent, target_is_directory=True)
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))


@pytest.mark.parametrize("robot,effort", [("spot", 50), ("go1", 23.7), ("vision60", 200)])
@pytest.mark.parametrize("sensors", ["false", "true"])
def test_quadruped_interfaces_match_the_model(description_index, robot, effort, sensors):
    xml = xacro.process_file(str(ROOT / f"{robot}_description/robots/{robot}.urdf.xacro"),
                             mappings={"floating_base_link": "false", "sensors": sensors}).toxml()
    model = ET.fromstring(xml)
    systems = model.findall("ros2_control")
    assert len(systems) == 1
    control = systems[0].findall("joint")
    assert len(control) == 12
    assert len({joint.get("name") for joint in control}) == 12
    for joint in control:
        physical = model.find(f"joint[@name='{joint.get('name')}']")
        assert float(physical.find("limit").get("effort")) == effort
        assert float(joint.find("command_interface/param[@name='max']").text) == effort
        assert float(joint.find("command_interface/param[@name='min']").text) == -effort
    assert model.find("transmission") is None
    assert model.find("joint[@type='floating']") is None
    assert model.find(".//plugin[@filename='libgazebo_ros_control.so']") is None


@pytest.mark.parametrize("robot", ["spot", "go1", "vision60"])
@pytest.mark.parametrize("sensors", ["false", "true"])
def test_geometry_mode_preserves_the_physical_model(description_index, robot, sensors):
    source = str(ROOT / f"{robot}_description/robots/{robot}.urdf.xacro")
    mappings = {"floating_base_link": "false", "sensors": sensors}
    simulation = ET.fromstring(xacro.process_file(source, mappings=mappings).toxml())
    geometry = ET.fromstring(xacro.process_file(
        source, mappings={**mappings, "gazebo": "false"},
    ).toxml())
    assert geometry.find("gazebo") is None
    assert geometry.find("ros2_control") is None
    assert geometry.find("transmission") is None
    for tag in ("link", "joint"):
        expected = {item.get("name"): ET.tostring(item) for item in simulation.findall(tag)}
        actual = {item.get("name"): ET.tostring(item) for item in geometry.findall(tag)}
        assert actual == expected  # Geometry, inertias, limits and sensor frames are unchanged.
    if sensors == "true":
        assert geometry.find("link[@name='%s']" % ("front_camera_optical_frame" if robot == "vision60" else "camera_optical_frame")) is not None


@pytest.mark.parametrize("filename", sorted((ROOT / "kinova_description/urdf").glob("*_standalone.xacro")))
def test_kinova_geometry_is_viewable_without_legacy_plugins(description_index, filename):
    model = ET.fromstring(xacro.process_file(str(filename)).toxml())
    names = [link.get("name") for link in model.findall("link")]
    assert names and len(names) == len(set(names))
    assert model.find("transmission") is None
    assert model.find(".//plugin") is None


def test_staged_joint_reset_marks_only_legs_for_early_release():
    pytest.importorskip("rclpy")
    go0_path = ROOT / "wolf_description_utils/scripts/ros2/go0"
    go0_loader = SourceFileLoader("wolf_go0", str(go0_path))
    go0 = module_from_spec(spec_from_loader(go0_loader.name, go0_loader))
    go0_loader.exec_module(go0)

    source = '<sdf version="1.9"><model name="spot"/></sdf>'
    joints = [("lf_haa_joint", 0.6), ("kinova_joint_2", 3.4)]
    staged = go0.inject_joint_reset_plugin(
        source, joints, "reset", base_reset_pose=(0.0, 0.0, 0.18, 0.0, 0.0, 0.0),
        delayed_joints={"kinova_joint_2"},
    )
    staged_plugin = ET.fromstring(staged).find("./model/plugin")
    assert [float(value) for value in staged_plugin.findtext("base_reset_pose").split()] == [
        0.0, 0.0, 0.18, 0.0, 0.0, 0.0,
    ]
    assert [joint.findtext("name") for joint in staged_plugin.findall("joint")
            if joint.findtext("release_with_base") == "true"] == ["lf_haa_joint"]
    legacy = go0.inject_joint_reset_plugin(source, joints, "reset")
    legacy_plugin = ET.fromstring(legacy).find("./model/plugin")
    assert legacy_plugin.find("base_reset_pose") is None
    assert legacy_plugin.find("joint/release_with_base") is None


def test_world_preparation_is_idempotent_and_preserves_configuration(tmp_path):
    original = tmp_path / "original.sdf"
    content = '<sdf version="1.9"><world name="test"><plugin name="gz::sim::systems::Physics" filename="custom"><custom>keep</custom></plugin></world></sdf>'
    original.write_text(content)
    prepared = WORLD.prepare_world(original, tmp_path)
    model = ET.parse(prepared)
    assert len(model.findall(".//plugin")) == len(WORLD.SYSTEMS)
    assert model.find(".//plugin[@filename='custom']/custom").text == "keep"
    assert model.find(".//plugin[@name='gz::sim::systems::Sensors']/render_engine").text == "ogre2"
    second = tmp_path / "second"
    second.mkdir()
    repeated = WORLD.prepare_world(prepared, second)
    assert len(ET.parse(repeated).findall(".//plugin")) == len(WORLD.SYSTEMS)
    assert original.read_text() == content


@pytest.mark.parametrize("content", ["<sdf/>", "<sdf><world/><world/></sdf>"])
def test_world_preparation_rejects_ambiguous_worlds(tmp_path, content):
    path = tmp_path / "bad.sdf"
    path.write_text(content)
    with pytest.raises(ValueError):
        WORLD.prepare_world(path, tmp_path)


def test_ros2_tuple_is_explicit():
    assert WORLD.resolve_system_plugin_prefix("jazzy") == "gz-sim"
    with pytest.raises(ValueError):
        WORLD.resolve_system_plugin_prefix("unsupported")


@pytest.mark.parametrize("script", ["create_urdf_model.sh", "create_gazebo_model.sh"])
def test_export_cli_rejects_invalid_paths_before_calling_ros(script):
    command = ["bash", str(ROOT / "wolf_description_utils/scripts" / script)]
    for args in ([], ["--robot"], ["--robot", "../escape"], ["--unknown"]):
        result = subprocess.run(command + args, capture_output=True)
        assert result.returncode == 2


@pytest.mark.parametrize(
    "robot,arm,profile,error",
    [
        ("spot", "kinova", "", "Paired MPC does not support an arm"),
        ("go1", "kinova", "spot_kinova_v1", "Paired MPC does not support an arm"),
        ("spot", "", "spot_kinova_v1", r"The coupled MPC profile requires the Spot\+Kinova model"),
    ],
)
def test_paired_planner_rejects_unsupported_arm_before_export(robot, arm, profile, error):
    context = LaunchContext()
    context.launch_configurations.update(robot_model=robot, arm_name=arm, mpc_contract_profile=profile)
    with pytest.raises(ValueError, match=error):
        PLANNER._planner(context)
