#!/usr/bin/env python3
"""Generate the waist+dual-arm MuJoCo model from the existing dual-arm MJCF."""

from __future__ import annotations

import argparse
import copy
import math
import xml.etree.ElementTree as ET
from pathlib import Path


def quat_from_rpy(roll: float, pitch: float, yaw: float) -> str:
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return f"{w:.8g} {x:.8g} {y:.8g} {z:.8g}"


def elem(tag: str, **attrs: object) -> ET.Element:
    e = ET.Element(tag)
    for key, value in attrs.items():
        e.set(key, str(value))
    return e


def inertial(pos: str, mass: str, fullinertia: str) -> ET.Element:
    return elem("inertial", pos=pos, mass=mass, fullinertia=fullinertia)


def mesh_geom(mesh: str, rgba: str, collision: bool = False, **attrs: object) -> ET.Element:
    common = {
        "type": "mesh",
        "rgba": rgba,
        "mesh": mesh,
    }
    if collision:
        common.update({"group": "3"})
    else:
        common.update({"contype": "0", "conaffinity": "0", "group": "1", "density": "0"})
    common.update(attrs)
    return elem("geom", **common)


def find_body(worldbody: ET.Element, name: str) -> ET.Element:
    for body in worldbody.findall("body"):
        if body.get("name") == name:
            return body
    raise RuntimeError(f"body {name!r} not found in source MJCF")


def copy_children(src_parent: ET.Element, dst_parent: ET.Element, tags: set[str]) -> None:
    for child in src_parent:
        if child.tag in tags:
            dst_parent.append(copy.deepcopy(child))


def add_waist_assets(asset: ET.Element) -> None:
    asset.append(elem("mesh", name="waist_base_link", file="base_link.STL"))
    asset.append(elem("mesh", name="waist_link1", file="link1.STL"))
    asset.append(elem("mesh", name="waist_link2", file="link2.STL"))
    asset.append(elem("mesh", name="waist_pitch_link", file="waist_pitch_link.STL"))
    asset.append(elem("mesh", name="waist_torso_link", file="torso_link.STL"))


def add_waist_tree(worldbody: ET.Element, old_worldbody: ET.Element) -> None:
    rgba_white = "0.898039 0.917647 0.929412 1"
    rgba_trans = "0.898039 0.917647 0.929412 0.25"
    rgba_blue = "0.792157 0.819608 0.933333 1"

    for child in old_worldbody:
      if child.tag in {"light"} or (child.tag == "geom" and child.get("name") == "floor"):
          worldbody.append(copy.deepcopy(child))

    worldbody.append(mesh_geom("waist_base_link", rgba_white))
    worldbody.append(mesh_geom(
        "waist_base_link", rgba_white, collision=True,
        contype="0", conaffinity="0"))
    worldbody.append(elem("site", name="imu", pos="0 0 0"))

    link1 = elem("body", name="link1", pos="0.0084709 0 0.057")
    link1.append(inertial(
        "-0.2527979 -0.0036542 0.0164405",
        "4.0838311",
        "0.0124773 0.0155094 0.0177917 -0.0000083 -0.0002858 0.0000085"))
    link1.append(elem(
        "joint", name="joint1", pos="0 0 0", axis="0 1 0",
        range="0 2.0944", actuatorfrcrange="-1500 1500",
        damping="0.2", frictionloss="0.0"))
    link1.append(elem("site", name="site_joint1", pos="0 0 0", size="0.001", type="sphere", rgba="1 0 0 1", group="4"))
    link1.append(mesh_geom("waist_link1", rgba_trans))
    link1.append(mesh_geom(
        "waist_link1", rgba_trans, collision=True,
        contype="0", conaffinity="0"))

    link2 = elem("body", name="link2", pos="-0.41 0 0.06")
    link2.append(inertial(
        "0.2041977 0.0038508 0.0639248",
        "3.2945943",
        "0.012829 0.0171059 0.0184366 -0.0000033 0.0006205 -0.0000177"))
    link2.append(elem(
        "joint", name="joint2", pos="0 0 0", axis="0 -1 0",
        range="0 2.0944", actuatorfrcrange="-1500 1500",
        damping="0.2", frictionloss="0.0"))
    link2.append(elem("site", name="site_joint2", pos="0 0 0", size="0.001", type="sphere", rgba="1 0 0 1", group="4"))
    link2.append(mesh_geom("waist_link2", rgba_trans))
    link2.append(mesh_geom(
        "waist_link2", rgba_trans, collision=True,
        contype="0", conaffinity="0"))

    pitch = elem("body", name="waist_pitch_link", pos="0.4085 0 0.19")
    pitch.append(inertial(
        "-0.0179541 0.0080932 0",
        "0.8198544",
        "0.0010637 0.0008371 0.0008467 0.0000016 0.0000002 0"))
    pitch.append(elem(
        "joint", name="waist_pitch_joint", pos="0 0 0", axis="0 1 0",
        range="0 3.926991", actuatorfrcrange="-400 400",
        damping="0.1", frictionloss="0.0"))
    pitch.append(elem("site", name="site_waist_pitch_joint", pos="0 0 0", size="0.001", type="sphere", rgba="1 0 0 1", group="4"))
    pitch.append(mesh_geom("waist_pitch_link", rgba_blue))
    pitch.append(mesh_geom(
        "waist_pitch_link", rgba_blue, collision=True,
        contype="0", conaffinity="0"))

    torso = elem(
        "body", name="torso_link", pos="-0.055 -0.0001 0",
        quat=quat_from_rpy(3.1416, -1.5708, 0.0))
    torso.append(inertial(
        "-0.0002993 0 -0.1356369",
        "3.2075016",
        "0.0143202 0.0147259 0.0088307 0.0000002 0.0000959 0"))
    torso.append(elem(
        "joint", name="waist_yaw_joint", pos="0 0 0", axis="0 0 1",
        range="-1.5708 1.5708", actuatorfrcrange="-400 400",
        damping="0.1", frictionloss="0.0"))
    torso.append(elem("site", name="site_waist_yaw_joint", pos="0 0 0", size="0.001", type="sphere", rgba="1 0 0 1", group="4"))
    torso.append(mesh_geom("waist_torso_link", rgba_white, quat=quat_from_rpy(-3.1415926, 0.0, 0.0)))
    torso.append(mesh_geom(
        "waist_torso_link", rgba_white, collision=True,
        quat=quat_from_rpy(-3.1415926, 0.0, 0.0),
        contype="0", conaffinity="0"))
    torso.append(elem("site", name="torso_middle_point", pos="0 0 -0.2565", size="0.01", rgba="0 1 0 1", group="4"))

    add_arm(torso, old_worldbody, "left")
    add_arm(torso, old_worldbody, "right")

    pitch.append(torso)
    link2.append(pitch)
    link1.append(link2)
    worldbody.append(link1)


def add_arm(torso: ET.Element, old_worldbody: ET.Element, side: str) -> None:
    if side == "left":
        mount_pos = "0 -0.075 -0.2565"
        base_quat = quat_from_rpy(0.0, 1.5708, 1.5708)
        root_quat = None
    else:
        mount_pos = "0 0.075 -0.2565"
        base_quat = quat_from_rpy(0.0, 1.5708, -1.5708)
        root_quat = quat_from_rpy(0.0, 0.0, 3.1416)

    mount = elem(
        "body", name=f"{side}_arm_attachment_point",
        pos=mount_pos, quat=quat_from_rpy(-3.1415926, 0.0, 0.0))
    base = elem("body", name=f"{side}_base_link", pos="0 0 0", quat=base_quat)
    base.append(inertial(
        "0.00017935 0.0018838 0.038665" if side == "left" else "0.00017935 -0.0018838 0.038665",
        "0.45399",
        "0.00031392 0.00034489 0.00052725 0 0 0"))
    base.append(mesh_geom(f"{side}_base_link", "0.79216 0.81961 0.93333 1"))
    base.append(mesh_geom(f"{side}_base_link_col", "0.79216 0.81961 0.93333 1", collision=True))

    root = copy.deepcopy(find_body(old_worldbody, f"{side}_link_1"))
    root.set("pos", "0 0 0.1355")
    if root_quat:
        root.set("quat", root_quat)
    elif "quat" in root.attrib:
        del root.attrib["quat"]
    base.append(root)
    mount.append(base)
    torso.append(mount)


def build_model(source: Path, output: Path) -> None:
    src_root = ET.parse(source).getroot()
    old_worldbody = src_root.find("worldbody")
    if old_worldbody is None:
        raise RuntimeError("source MJCF has no worldbody")

    root = elem("mujoco", model="waist_dual_arm_robot")
    compiler = copy.deepcopy(src_root.find("compiler"))
    if compiler is None:
        compiler = elem("compiler")
    compiler.set("angle", "radian")
    compiler.set("meshdir", "../meshes/")
    compiler.set("balanceinertia", "true")
    root.append(compiler)
    copy_children(src_root, root, {"option", "visual", "statistic"})

    old_asset = src_root.find("asset")
    asset = elem("asset")
    if old_asset is not None:
        for child in old_asset:
            asset.append(copy.deepcopy(child))
    add_waist_assets(asset)
    root.append(asset)

    worldbody = elem("worldbody")
    add_waist_tree(worldbody, old_worldbody)
    root.append(worldbody)

    for tag in ("equality",):
        child = src_root.find(tag)
        if child is not None:
            root.append(copy.deepcopy(child))

    actuator = elem("actuator")
    actuator.append(elem("motor", name="act_joint1", joint="joint1", gear="1", ctrllimited="true", ctrlrange="-1500 1500"))
    actuator.append(elem("motor", name="act_joint2", joint="joint2", gear="1", ctrllimited="true", ctrlrange="-1500 1500"))
    actuator.append(elem("motor", name="act_waist_pitch", joint="waist_pitch_joint", gear="1", ctrllimited="true", ctrlrange="-400 400"))
    actuator.append(elem("motor", name="act_waist_yaw", joint="waist_yaw_joint", gear="1", ctrllimited="true", ctrlrange="-400 400"))
    old_actuator = src_root.find("actuator")
    if old_actuator is not None:
        for child in old_actuator:
            actuator.append(copy.deepcopy(child))
    root.append(actuator)

    sensor = elem("sensor")
    for joint in ("joint1", "joint2", "waist_pitch_joint", "waist_yaw_joint"):
        sensor.append(elem("jointpos", name=f"{joint}_pos", joint=joint))
    old_sensor = src_root.find("sensor")
    if old_sensor is not None:
        for child in old_sensor.findall("jointpos"):
            sensor.append(copy.deepcopy(child))
    for joint in ("joint1", "joint2", "waist_pitch_joint", "waist_yaw_joint"):
        sensor.append(elem("jointvel", name=f"{joint}_vel", joint=joint))
    if old_sensor is not None:
        for child in old_sensor.findall("jointvel"):
            sensor.append(copy.deepcopy(child))
    sensor.append(elem("torque", name="joint1_torque", site="site_joint1"))
    sensor.append(elem("torque", name="joint2_torque", site="site_joint2"))
    sensor.append(elem("torque", name="waist_pitch_joint_torque", site="site_waist_pitch_joint"))
    sensor.append(elem("torque", name="waist_yaw_joint_torque", site="site_waist_yaw_joint"))
    if old_sensor is not None:
        for child in old_sensor:
            if child.tag not in {"jointpos", "jointvel"}:
                sensor.append(copy.deepcopy(child))
    root.append(sensor)

    for tag in ("contact",):
        child = src_root.find(tag)
        if child is not None:
            root.append(copy.deepcopy(child))

    keyframe = copy.deepcopy(src_root.find("keyframe"))
    if keyframe is not None:
        for key in keyframe.findall("key"):
            qpos = key.get("qpos", "")
            key.set("qpos", ("0 0 0 0 " + qpos).strip())
        root.append(keyframe)

    ET.indent(root, space="  ")
    output.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(output, encoding="utf-8", xml_declaration=False)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    build_model(args.source, args.output)


if __name__ == "__main__":
    main()
