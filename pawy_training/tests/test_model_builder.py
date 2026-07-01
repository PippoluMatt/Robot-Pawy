# ruff: noqa: E501

import shutil
from pathlib import Path

import pytest

from pawy.contracts import ACTION_NAMES
from pawy.model import build_mujoco_model

MINIMAL_URDF = """<?xml version="1.0" ?>
<robot name="pawy">
  <link name="base_footprint"/>
  <link name="base_link">
    <inertial><origin xyz="0 0 0"/><mass value="10"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 0.6264"/><geometry><box size="0.6 0.5 0.3"/></geometry></visual>
    <collision><origin xyz="0 0 0.6264"/><geometry><box size="0.6 0.5 0.3"/></geometry></collision>
  </link>
  <joint name="base_footprint_joint" type="fixed"><parent link="base_footprint"/><child link="base_link"/></joint>
  <link name="left_hip_link"><inertial><mass value="0.6"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial><collision><geometry><box size="0.04 0.04 0.2"/></geometry></collision></link>
  <joint name="left_hip_joint" type="revolute"><parent link="base_link"/><child link="left_hip_link"/><axis xyz="0 1 0"/><limit lower="-1.5708" upper="1.5708" effort="70" velocity="5"/></joint>
  <link name="left_knee_link"><inertial><mass value="0.6"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial><collision><geometry><box size="0.04 0.04 0.2"/></geometry></collision></link>
  <joint name="left_knee_joint" type="revolute"><parent link="left_hip_link"/><child link="left_knee_link"/><axis xyz="0 1 0"/><limit lower="-1.5708" upper="1.5708" effort="70" velocity="5"/></joint>
  <link name="left_wheel_link"><inertial><mass value="2"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial><collision><geometry><cylinder radius="0.13" length="0.03"/></geometry></collision></link>
  <joint name="left_wheel_joint" type="continuous"><parent link="left_knee_link"/><child link="left_wheel_link"/><axis xyz="0 1 0"/><limit effort="20" velocity="50"/></joint>
  <link name="right_hip_link"><inertial><mass value="0.6"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial><collision><geometry><box size="0.04 0.04 0.2"/></geometry></collision></link>
  <joint name="right_hip_joint" type="revolute"><parent link="base_link"/><child link="right_hip_link"/><axis xyz="0 1 0"/><limit lower="-1.5708" upper="1.5708" effort="70" velocity="5"/></joint>
  <link name="right_knee_link"><inertial><mass value="0.6"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial><collision><geometry><box size="0.04 0.04 0.2"/></geometry></collision></link>
  <joint name="right_knee_joint" type="revolute"><parent link="right_hip_link"/><child link="right_knee_link"/><axis xyz="0 1 0"/><limit lower="-1.5708" upper="1.5708" effort="70" velocity="5"/></joint>
  <link name="right_wheel_link"><inertial><mass value="2"/><inertia ixx="0.01" iyy="0.01" izz="0.01" ixy="0" ixz="0" iyz="0"/></inertial><collision><geometry><cylinder radius="0.13" length="0.03"/></geometry></collision></link>
  <joint name="right_wheel_joint" type="continuous"><parent link="right_knee_link"/><child link="right_wheel_link"/><axis xyz="0 1 0"/><limit effort="20" velocity="50"/></joint>
</robot>
"""


def test_build_mujoco_model_adds_free_base_ground_and_actuators(tmp_path: Path) -> None:
    if shutil.which("xacro") is None:
        pytest.skip("xacro CLI is not installed")
    pytest.importorskip("mujoco")
    import mujoco

    xacro_path = tmp_path / "minimal.urdf.xacro"
    xacro_path.write_text(MINIMAL_URDF)
    output_path = tmp_path / "pawy.xml"

    build_mujoco_model(xacro_path=xacro_path, output_path=output_path, description_root=tmp_path)

    model = mujoco.MjModel.from_xml_path(str(output_path))
    assert model.nq == 13
    assert model.nu == 6
    assert (
        tuple(
            mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id)
            for actuator_id in range(model.nu)
        )
        == ACTION_NAMES
    )
