"""Render the real model and verify its mechanical, payload and asset contracts."""
import hashlib
import json
from pathlib import Path
import shlex
from urllib.parse import unquote, urlparse
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
REPOSITORY = PACKAGE.parent


@pytest.fixture
def description_index(tmp_path, monkeypatch):
    index = tmp_path / "share/ament_index/resource_index/packages"
    index.mkdir(parents=True)
    for package in REPOSITORY.glob("*/package.xml"):
        name = package.parent.name
        (index / name).touch()
        (tmp_path / "share" / name).symlink_to(package.parent, target_is_directory=True)
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))


def render(sensors="true", gazebo="true", robot_name="fleet/vision60"):
    document = xacro.process_file(str(PACKAGE / "robots/vision60.urdf.xacro"), mappings={
        "sensors": sensors, "gazebo": gazebo, "robot_name": robot_name,
        "floating_base_link": "false", "period": "0.004",
    })
    return ET.fromstring(document.toxml())


def mesh_path(uri):
    parsed = urlparse(uri)
    if parsed.scheme == "package":
        return (Path(get_package_share_directory(parsed.netloc)) / unquote(parsed.path.lstrip("/"))).resolve()
    if parsed.scheme == "file":
        return Path(unquote(parsed.path)).resolve()
    raise AssertionError(f"Unsupported model resource URI: {uri}")


def referenced_assets(model):
    """Follow actual mesh/material/image references, failing on missing files."""
    pending = [mesh_path(mesh.get("filename")) for mesh in model.findall(".//mesh")]
    visited = set()
    while pending:
        path = pending.pop().resolve()
        assert path.is_file(), f"Missing referenced resource: {path}"
        if path in visited:
            continue
        visited.add(path)
        if path.suffix == ".obj":
            for line in path.read_text().splitlines():
                if line.startswith("mtllib "):
                    pending.extend(path.parent / name for name in shlex.split(line)[1:])
        elif path.suffix == ".mtl":
            for line in path.read_text().splitlines():
                if line.startswith(("map_", "bump ", "disp ", "decal ")):
                    pending.append(path.parent / shlex.split(line)[-1])
        elif path.suffix == ".dae":
            for image in ET.parse(path).findall(".//{*}library_images/{*}image/{*}init_from"):
                assert image.text
                pending.append(path.parent / unquote(image.text))
    return visited


@pytest.mark.parametrize("sensors,mass", [("false", 48.8), ("true", 49.91)])
def test_physical_model_preserves_calibrated_geometry_and_payload(description_index, sensors, mass):
    model = render(sensors=sensors, gazebo="false")
    assert sum(float(item.get("value")) for item in model.findall("link/inertial/mass")) == pytest.approx(mass)
    assert model.find("joint[@type='floating']") is None
    assert model.find("gazebo") is None and model.find("ros2_control") is None
    joints = {joint.get("name"): joint for joint in model.findall("joint[@type='revolute']")}
    assert set(joints) == {f"{leg}_{joint}_joint" for leg in ("lf", "lh", "rf", "rh")
                           for joint in ("haa", "hfe", "kfe")}
    for joint in joints.values():
        assert float(joint.find("limit").get("effort")) == 200.0
        assert float(joint.find("limit").get("velocity")) == 10.0
    # Explicit front/rear and left/right offsets prevent accidental symmetrization.
    for leg, hip_x, hip_y, foot_xyz in (
        ("lf", 0.345, 0.158, (-0.011047332, -0.002729979, -0.326756031)),
        ("rf", 0.345, -0.158, (-0.011047332, 0.002729979, -0.326756031)),
        ("lh", -0.335, 0.158, (-0.011514037, -0.002751970, -0.324607230)),
        ("rh", -0.335, -0.158, (-0.011514037, 0.002751970, -0.324607230)),
    ):
        origin = model.find(f"joint[@name='{leg}_haa_joint']/origin").get("xyz")
        assert [float(value) for value in origin.split()] == pytest.approx((hip_x, hip_y, 0.01))
        origin = model.find(f"joint[@name='{leg}_foot_joint']/origin").get("xyz")
        assert [float(value) for value in origin.split()] == pytest.approx(foot_xyz)
    assert (model.find("link[@name='front_camera_optical_frame']") is not None) == (sensors == "true")


@pytest.mark.parametrize("sensors", ["false", "true"])
def test_shared_control_system_matches_semantic_posture_and_keeps_required_imu(description_index, sensors):
    model = render(sensors=sensors)
    semantic = ET.parse(PACKAGE / "robots/vision60.srdf.xacro")
    posture = {joint.get("name"): float(joint.get("value"))
               for joint in semantic.findall("group_state[@name='standup']/joint")}
    systems = model.findall("ros2_control")
    assert len(systems) == 1
    assert systems[0].findtext("hardware/plugin") == "gz_ros2_control/GazeboSimSystem"
    actual = {}
    for joint in systems[0].findall("joint"):
        assert joint.find("command_interface").get("name") == "effort"
        assert float(joint.findtext("command_interface/param[@name='max']")) == 200.0
        assert float(joint.findtext("command_interface/param[@name='min']")) == -200.0
        actual[joint.get("name")] = float(joint.findtext("state_interface[@name='position']/param"))
    assert actual == posture
    imu = systems[0].find("sensor[@name='imu']")
    assert imu.findtext("param[@name='frame_id']") == "trunk_imu"
    assert len(imu.findall("state_interface")) == 10
    simulated_imu = model.find("gazebo[@reference='trunk_imu']/sensor[@name='imu']")
    assert simulated_imu.get("type") == "imu"
    assert float(simulated_imu.findtext("update_rate")) == 250.0
    assert simulated_imu.findtext("gz_frame_id") == "trunk_imu"
    assert simulated_imu.findtext("topic").lstrip("/") == "fleet/vision60/imu/data"
    assert model.findall(".//sensor[@type='contact']") == []


@pytest.mark.parametrize("robot_name", ["", "vision60", "fleet/vision60"])
def test_shared_perception_preserves_topics_frames_and_sensor_settings(description_index, robot_name):
    model = render(robot_name=robot_name)
    prefix = robot_name + "/" if robot_name else ""
    sensors = {sensor.get("name"): sensor for sensor in model.findall("gazebo/sensor")}
    assert set(sensors) == {"imu", "lidar", "gnss", "front_camera"}
    for name, topic, frame in (
        ("imu", "imu/data", "trunk_imu"),
        ("lidar", "scan", "velodyne_mount"),
        ("gnss", "gps/fix", "base_link"),
        ("front_camera", "camera/front/image_raw", "front_camera_optical_frame"),
    ):
        assert sensors[name].findtext("topic").lstrip("/") == prefix + topic
        assert sensors[name].findtext("gz_frame_id") == frame
        assert model.find(f"link[@name='{frame}']") is not None
    lidar = sensors["lidar"]
    assert lidar.findtext("lidar/scan/horizontal/samples") == "720"
    assert lidar.findtext("lidar/scan/vertical/samples") == "32"
    assert float(lidar.findtext("lidar/range/resolution")) == 0.02
    assert float(lidar.findtext("lidar/range/min")) == 0.2
    assert float(lidar.findtext("lidar/range/max")) == 100.0
    camera = sensors["front_camera"].find("camera")
    assert camera.findtext("camera_info_topic").lstrip("/") == prefix + "camera/front/camera_info"
    assert camera.findtext("image/width") == "640" and camera.findtext("image/height") == "480"
    assert float(camera.findtext("horizontal_fov")) == 1.047
    assert camera.findtext("image/format") == "R8G8B8"
    assert sensors["gnss"].get("type") == "navsat"


def test_asset_manifest_is_exact_and_all_transitive_resources_resolve(description_index):
    manifest = json.loads((PACKAGE / "meshes/assets.json").read_text())
    recorded = {PACKAGE / item["path"]: item for item in manifest["assets"]}
    actual = {path for path in (PACKAGE / "meshes").rglob("*") if path.is_file() and path.name != "assets.json"}
    assert set(recorded) == actual
    for path, item in recorded.items():
        assert path.stat().st_size == item["bytes"]
        assert hashlib.sha256(path.read_bytes()).hexdigest() == item["sha256"]
    sensorless = referenced_assets(render(sensors="false", gazebo="false"))
    equipped = referenced_assets(render(sensors="true", gazebo="false"))
    assert sensorless == {path.resolve() for path in recorded}
    shared = Path(get_package_share_directory("sensors_description")) / "meshes/velodyne"
    assert equipped - sensorless == {(shared / "velodyne.dae").resolve(), (shared / "spot_mat.png").resolve()}


def test_navigation_is_data_and_controller_keeps_existing_local_frame_contract():
    params = yaml.safe_load((PACKAGE / "params/vision60_params.ros2.yaml").read_text())
    controller = params["/**/wolf_controller"]["ros__parameters"]
    assert controller["tf_prefix"] == "/" and controller["odom_topic"] == "odom"
    nav = yaml.safe_load((PACKAGE / "params/nav2.yaml").read_text())
    assert nav["amcl"]["ros__parameters"]["base_frame_id"] == "base_footprint"
    package = ET.parse(PACKAGE / "package.xml")
    dependencies = {item.text for item in package.findall("exec_depend")}
    assert {"wolf_description_utils", "sensors_description", "wolf_controller"} <= dependencies
    assert not any(name.startswith("nav2_") for name in dependencies)
    assert "wolf_planner" not in dependencies  # Controller-only installation remains usable.
    assert not (PACKAGE / "launch/control.launch.py").exists()
    assert not (PACKAGE / "scripts").exists()
