from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path


@dataclass
class MuJoCoSimConfig:
    robot_name: str
    package_root: Path
    source_urdf_path: Path
    temp_dir: Path
    package_prefix: str
    max_stl_faces: int
    gravity: bool
    disable_world_contacts: bool
    joint_damping: float
    joint_frictionloss: float
    joint_armature: float
    arm_actuator_kp: float
    arm_actuator_kv: float
    gripper_actuator_kp: float
    gripper_actuator_kv: float
    arm_actuator_force: float
    gripper_actuator_force: float
    joint_names: list[str]
    gripper_names: list[str]
    joint_cmd_topic: str
    gripper_cmd_topic: str
    joint_states_topic: str
    gripper_states_topic: str
    enable_gui_control: bool
    enable_test_cube: bool
    test_cube_size: float
    test_cube_pos: list[float]
    test_cube_mass: float
    test_cube_friction: list[float]
    test_cube_condim: int
    gripper_finger_friction: list[float]
    gripper_finger_condim: int
    world_collision_keep_keywords: list[str]
    enable_support_plane: bool
    support_plane_z: float
    support_plane_thickness: float
    support_plane_friction: list[float]
    support_plane_condim: int
