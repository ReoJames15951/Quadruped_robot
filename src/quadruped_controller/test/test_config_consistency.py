import os
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from quadruped_controller.kinematics import JOINT_ORDER, LEGS, ik_foot, fk_foot

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
CONTROL_YAML = os.path.join(REPO, "src", "quadruped_description", "config",
                            "quadruped_control.yaml")
XACRO = os.path.join(REPO, "src", "quadruped_description", "urdf", "quadruped.xacro")

STAND = {
    "front_left": [0.19, 0.115, -0.24],
    "front_right": [0.19, -0.115, -0.24],
    "rear_left": [-0.19, 0.115, -0.24],
    "rear_right": [-0.19, -0.115, -0.24],
}


def test_yaml_joint_order_matches_controller():
    with open(CONTROL_YAML) as f:
        cfg = yaml.safe_load(f)
    joints = cfg["quadruped"]["joint_group_position_controller"]["ros__parameters"]["joints"]
    assert joints == JOINT_ORDER


def test_yaml_controller_interfaces_are_position():
    with open(CONTROL_YAML) as f:
        cfg = yaml.safe_load(f)
    jgpc = cfg["quadruped"]["joint_group_position_controller"]["ros__parameters"]
    assert jgpc["command_interfaces"] == ["position"]


def _local(tag):
    return tag.rsplit("}", 1)[-1] if "}" in tag else tag


def test_xacro_revolute_joints_match_controller():
    root = ET.parse(XACRO).getroot()
    template = None
    for e in root.iter():
        if _local(e.tag) == "macro" and e.attrib.get("name") == "leg":
            template = e
            break
    assert template is not None
    joints = [c.attrib["name"] for c in template.iter("joint")
              if c.attrib.get("type") == "revolute"]
    assert joints == ["${prefix}_hip_abduction", "${prefix}_hip_flexion",
                      "${prefix}_knee_flexion"]

    invocations = []
    for e in root.iter():
        if _local(e.tag) == "leg":
            invocations.append(e.attrib["prefix"])
    assert invocations == ["front_left", "front_right", "rear_left", "rear_right"]
    assert len(invocations) == 4

    expected = [f"{p}_{j}" for p in invocations for j in
                ("hip_abduction", "hip_flexion", "knee_flexion")]
    assert expected == JOINT_ORDER


def test_xacro_joint_limits_within_solver_range():
    root = ET.parse(XACRO).getroot()
    for e in root.iter("joint"):
        if e.attrib.get("type") != "revolute":
            continue
        limit = e.find("limit")
        assert limit is not None
        lower, upper = float(limit.attrib["lower"]), float(limit.attrib["upper"])
        assert lower <= 0.0 <= upper


def test_spawn_stand_pose_is_reachable():
    for leg in LEGS:
        target = np.array(STAND[leg.name])
        q = ik_foot(leg, target)
        rec = fk_foot(leg, q)
        assert np.linalg.norm(rec - target) < 1e-9
        assert len(q) == 3