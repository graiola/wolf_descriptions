#!/usr/bin/env python3

"""Render the shared RGB mono camera macro and verify its ROS optical-frame contract."""

import math
import pathlib
import tempfile
import xml.etree.ElementTree as ET

import xacro


MACRO_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "urdfs"
    / "sensors"
    / "rgb_camera.gazebo.xacro"
)

XACRO_NS = "http://ros.org/wiki/xacro"


def _load_macro_body() -> ET.Element:
    """Parse the *production* xacro file directly (no xacro binary needed).

    This is a hermetic, deterministic proof that the shipped
    rgb_camera.gazebo.xacro carries the truthful REP-103 optical topology
    and gz_frame_id binding, independent of whether a `xacro` renderer is
    installed in the environment.
    """
    tree = ET.parse(MACRO_PATH)
    macro = tree.getroot().find(f"{{{XACRO_NS}}}macro")
    assert macro is not None, "rgb_camera macro not found in production xacro"
    return macro


def render_camera(namespace: str) -> ET.Element:
    wrapper = f"""<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="camera_contract">
  <xacro:include filename="{MACRO_PATH}"/>
  <link name="base_link"/>
  <xacro:rgb_camera
      name="camera"
      namespace="{namespace}"
      update_rate="30"
      image_width="640"
      image_height="480"
      fov="1.047"
      near="0.1"
      far="10.0"
      parent_link="base_link"
      origin_xyz="0 0 0"
      origin_rpy="0 0 0"/>
</robot>
"""
    with tempfile.NamedTemporaryFile(mode="w", suffix=".urdf.xacro") as source:
        source.write(wrapper)
        source.flush()
        return ET.fromstring(xacro.process_file(source.name).toxml())


def test_production_xacro_declares_rep103_optical_topology():
    """F1: the shipped xacro must define the static optical TF topology."""
    macro = _load_macro_body()

    optical_link = macro.find("./link[@name='${name}_optical_frame']")
    assert optical_link is not None, "missing ${name}_optical_frame link"

    joint = macro.find("./joint[@name='${name}_optical_joint']")
    assert joint is not None, "missing ${name}_optical_joint"
    assert joint.attrib.get("type") == "fixed"
    assert joint.find("parent").attrib["link"] == "${name}_link"
    assert joint.find("child").attrib["link"] == "${name}_optical_frame"

    # REP-103 body->optical rotation, expressed with xacro's pi property.
    rpy = joint.find("origin").attrib["rpy"].split()
    assert rpy == ["-${pi", "/", "2}", "0", "-${pi", "/", "2}"], (
        f"unexpected optical rotation: {joint.find('origin').attrib['rpy']!r}"
    )


def test_shared_sensor_binds_the_rendered_optical_frame():
    """The physical wrapper delegates to the shared sensor-only implementation."""
    robot = render_camera("robot")
    assert robot.find(".//gz_frame_id").text == "robot/camera_optical_frame"
    assert robot.find(".//sensor").attrib["type"] == "camera"
    assert robot.find(".//sensor/camera/camera_info_topic").text == "robot/camera/camera_info"


def test_namespaced_camera_renders_truthful_optical_child_and_sensor_frame():
    robot = render_camera("ugv_1")

    assert robot.find("./link[@name='camera_link']") is not None
    assert robot.find("./link[@name='camera_optical_frame']") is not None

    joint = robot.find("./joint[@name='camera_optical_joint']")
    assert joint is not None
    assert joint.find("parent").attrib["link"] == "camera_link"
    assert joint.find("child").attrib["link"] == "camera_optical_frame"
    rpy = [float(value) for value in joint.find("origin").attrib["rpy"].split()]
    assert math.isclose(rpy[0], -math.pi / 2.0, abs_tol=1e-6)
    assert math.isclose(rpy[1], 0.0, abs_tol=1e-12)
    assert math.isclose(rpy[2], -math.pi / 2.0, abs_tol=1e-6)

    assert robot.find(".//gz_frame_id").text == "ugv_1/camera_optical_frame"


def test_unnamespaced_camera_uses_the_same_optical_contract():
    robot = render_camera("")
    assert robot.find(".//gz_frame_id").text == "camera_optical_frame"


def test_namespaced_camera_renders_image_and_camera_info_topics():
    robot = render_camera("ugv_1")
    assert robot.find(".//topic").text == "ugv_1/camera/image"
    assert robot.find(".//camera_info_topic").text == "ugv_1/camera/camera_info"

