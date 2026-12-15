from __future__ import annotations

from pathlib import Path
import shutil
import struct
import xml.etree.ElementTree as ET

import mujoco

from config import MuJoCoSimConfig


class MuJoCoSim:
    """MuJoCo 双臂仿真主体，包含模型构建与 ROS2 话题联动。"""

    def __init__(self, config: MuJoCoSimConfig) -> None:
        self.config = config
        self.temp_urdf_path = self.config.temp_dir / self.config.source_urdf_path.name
        self.temp_mjcf_path = (
            self.config.temp_dir / f"{self.config.source_urdf_path.stem}.mjcf.xml"
        )
        self.topic_config = None
        if not self.config.enable_gui_control:
            from ros2_interface import MuJoCoRos2TopicConfig

            self.topic_config = MuJoCoRos2TopicConfig(
                joint_names=self.config.joint_names,
                gripper_names=self.config.gripper_names,
                joint_cmd_topic=self.config.joint_cmd_topic,
                gripper_cmd_topic=self.config.gripper_cmd_topic,
                joint_states_topic=self.config.joint_states_topic,
                gripper_states_topic=self.config.gripper_states_topic,
            )

    def _is_airbot_play_dual(self) -> bool:
        """当前配置是否为 Airbot Play 双臂。"""

        return self.config.robot_name == "airbot_play_dual"

    def _is_so101(self) -> bool:
        """当前配置是否为 SO101。"""

        return self.config.robot_name == "so101"

    def resolve_package_uri(self, uri: str) -> Path | None:
        if not uri.startswith(self.config.package_prefix):
            return None

        relative_path = uri.removeprefix(self.config.package_prefix)
        candidate = self.config.package_root / relative_path
        if not candidate.exists():
            raise FileNotFoundError(f"Resolved mesh path does not exist: {candidate}")
        return candidate

    def is_binary_stl(self, mesh_path: Path) -> bool:
        if mesh_path.suffix.lower() != ".stl":
            return False

        size = mesh_path.stat().st_size
        if size < 84:
            return False

        with mesh_path.open("rb") as mesh_file:
            mesh_file.seek(80)
            face_count = struct.unpack("<I", mesh_file.read(4))[0]
        return 84 + face_count * 50 == size

    def reduce_binary_stl(self, source_path: Path, dest_path: Path) -> bool:
        with source_path.open("rb") as source_file:
            header = source_file.read(80)
            face_count = struct.unpack("<I", source_file.read(4))[0]
            triangles = [source_file.read(50) for _ in range(face_count)]

        if face_count <= self.config.max_stl_faces:
            return False

        step = face_count / self.config.max_stl_faces
        selected = []
        next_index = 0.0
        used = set()
        while len(selected) < self.config.max_stl_faces:
            index = min(int(next_index), face_count - 1)
            if index not in used:
                selected.append(triangles[index])
                used.add(index)
            next_index += step

        with dest_path.open("wb") as dest_file:
            dest_file.write(header)
            dest_file.write(struct.pack("<I", len(selected)))
            for triangle in selected:
                dest_file.write(triangle)

        return True

    def stage_mesh(self, mesh_path: Path) -> str:
        relative_path = mesh_path.relative_to(self.config.package_root)
        staged_name = "__".join(relative_path.parts)
        staged_path = self.config.temp_dir / staged_name

        if staged_path.exists():
            return staged_name

        if self.is_binary_stl(mesh_path):
            reduced = self.reduce_binary_stl(mesh_path, staged_path)
            if not reduced:
                shutil.copy2(mesh_path, staged_path)
        else:
            shutil.copy2(mesh_path, staged_path)

        return staged_name

    def build_temp_urdf(self) -> Path:
        if not self.config.source_urdf_path.exists():
            raise FileNotFoundError(
                f"Source URDF not found: {self.config.source_urdf_path}"
            )

        self.config.temp_dir.mkdir(exist_ok=True)

        tree = ET.parse(self.config.source_urdf_path)
        root = tree.getroot()

        for mesh in root.findall(".//mesh"):
            filename = mesh.get("filename")
            if not filename:
                continue

            resolved_path = self.resolve_package_uri(filename)
            if resolved_path is None:
                continue

            mesh.set("filename", self.stage_mesh(resolved_path))

        tree.write(self.temp_urdf_path, encoding="utf-8", xml_declaration=True)
        return self.temp_urdf_path

    def add_actuators_to_mjcf(self, model: mujoco.MjModel) -> int:
        mujoco.mj_saveLastXML(str(self.temp_mjcf_path), model)
        tree = ET.parse(self.temp_mjcf_path)
        root = tree.getroot()

        self.add_support_plane_to_mjcf(root)
        self.add_test_cube_to_mjcf(root)

        actuator_elem = root.find("actuator")
        if actuator_elem is not None:
            root.remove(actuator_elem)
        actuator_elem = ET.SubElement(root, "actuator")

        actuator_count = 0
        for joint_id in range(model.njnt):
            joint_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
            if not joint_name:
                continue

            joint_type = int(model.jnt_type[joint_id])
            if joint_type not in (
                int(mujoco.mjtJoint.mjJNT_HINGE),
                int(mujoco.mjtJoint.mjJNT_SLIDE),
            ):
                continue

            lower, upper = model.jnt_range[joint_id]
            is_gripper = joint_type == int(mujoco.mjtJoint.mjJNT_SLIDE)
            kp = (
                self.config.gripper_actuator_kp
                if is_gripper
                else self.config.arm_actuator_kp
            )
            kv = (
                self.config.gripper_actuator_kv
                if is_gripper
                else self.config.arm_actuator_kv
            )
            force = (
                self.config.gripper_actuator_force
                if is_gripper
                else self.config.arm_actuator_force
            )
            ET.SubElement(
                actuator_elem,
                "position",
                name=f"{joint_name}_position",
                joint=joint_name,
                kp=str(kp),
                kv=str(kv),
                ctrllimited="true",
                ctrlrange=f"{lower} {upper}",
                forcelimited="true",
                forcerange=f"{-force} {force}",
            )
            actuator_count += 1

        tree.write(self.temp_mjcf_path, encoding="utf-8", xml_declaration=True)
        return actuator_count

    def add_support_plane_to_mjcf(self, root: ET.Element) -> None:
        if not self.config.enable_support_plane:
            return
        if len(self.config.support_plane_friction) != 3:
            raise ValueError(
                "support_plane_friction must contain 3 values: [slide, torsion, roll]"
            )
        if self.config.support_plane_condim <= 0:
            raise ValueError("support_plane_condim must be > 0")
        if self.config.support_plane_thickness <= 0.0:
            raise ValueError("support_plane_thickness must be > 0")

        worldbody = root.find("worldbody")
        if worldbody is None:
            raise RuntimeError("Invalid MJCF: missing <worldbody>")

        friction = " ".join(str(v) for v in self.config.support_plane_friction)
        half_thickness = 0.5 * self.config.support_plane_thickness
        center_z = self.config.support_plane_z - half_thickness
        support_body = ET.SubElement(
            worldbody,
            "body",
            name="support_plane_body",
            pos="0 0 0",
        )
        ET.SubElement(
            support_body,
            "geom",
            name="support_plane",
            type="box",
            pos=f"0 0 {center_z}",
            size=f"2 2 {half_thickness}",
            friction=friction,
            condim=str(self.config.support_plane_condim),
            solref="0.001 1",
            solimp="0.999 0.9999 0.0001",
            rgba="0.6 0.6 0.6 0.2",
            contype="1",
            conaffinity="1",
        )

    def add_test_cube_to_mjcf(self, root: ET.Element) -> None:
        if not self.config.enable_test_cube:
            return

        if len(self.config.test_cube_pos) != 3:
            raise ValueError("test_cube_pos must contain exactly 3 values: [x, y, z]")
        if self.config.test_cube_size <= 0.0:
            raise ValueError("test_cube_size must be > 0")
        if self.config.test_cube_mass <= 0.0:
            raise ValueError("test_cube_mass must be > 0")
        if len(self.config.test_cube_friction) != 3:
            raise ValueError(
                "test_cube_friction must contain 3 values: [slide, torsion, roll]"
            )
        if self.config.test_cube_condim <= 0:
            raise ValueError("test_cube_condim must be > 0")

        worldbody = root.find("worldbody")
        if worldbody is None:
            raise RuntimeError("Invalid MJCF: missing <worldbody>")

        cube_half = 0.5 * self.config.test_cube_size
        cube_pos = " ".join(str(v) for v in self.config.test_cube_pos)
        cube_size = f"{cube_half} {cube_half} {cube_half}"
        cube_friction = " ".join(str(v) for v in self.config.test_cube_friction)

        cube_body = ET.SubElement(
            worldbody,
            "body",
            name="test_cube",
            pos=cube_pos,
        )
        ET.SubElement(cube_body, "freejoint", name="test_cube_freejoint")
        ET.SubElement(
            cube_body,
            "geom",
            name="test_cube_geom",
            type="box",
            size=cube_size,
            mass=str(self.config.test_cube_mass),
            friction=cube_friction,
            condim=str(self.config.test_cube_condim),
            solref="0.001 1",
            solimp="0.999 0.9999 0.0001",
            rgba="0.95 0.2 0.2 1",
            contype="1",
            conaffinity="1",
        )

    def disable_base_world_contacts(self, model: mujoco.MjModel) -> int:
        disabled = 0
        keep_keywords = [
            keyword.lower() for keyword in self.config.world_collision_keep_keywords
        ]
        for geom_id in range(model.ngeom):
            if model.geom_bodyid[geom_id] != 0:
                continue
            if model.geom_type[geom_id] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            geom_name = (
                mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
            )
            lowered_name = geom_name.lower()
            if any(keyword and keyword in lowered_name for keyword in keep_keywords):
                continue
            model.geom_contype[geom_id] = 0
            model.geom_conaffinity[geom_id] = 0
            disabled += 1
        return disabled

    def apply_gripper_contact_defaults(self, model: mujoco.MjModel) -> int:
        # 这组 finger 接触增强规则是按 Airbot 双指夹爪命名写的。
        # SO101 第一阶段只要求模型能导入并通过 GUI 控关节，这里先不强行套旧规则。
        if self._is_so101():
            return 0

        if len(self.config.gripper_finger_friction) != 3:
            raise ValueError(
                "gripper_finger_friction must contain 3 values: [slide, torsion, roll]"
            )
        if self.config.gripper_finger_condim <= 0:
            raise ValueError("gripper_finger_condim must be > 0")

        updated = 0
        for geom_id in range(model.ngeom):
            geom_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id)
            body_id = int(model.geom_bodyid[geom_id])
            body_name = (
                mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
            )

            lowered_geom = (geom_name or "").lower()
            lowered_body = body_name.lower()

            # URDF 导入后很多 geom 没有名称，使用 body 名称匹配 finger。
            if "gripper" not in lowered_geom and "gripper" not in lowered_body:
                continue
            if "finger" not in lowered_geom and "finger" not in lowered_body:
                continue
            model.geom_friction[geom_id] = self.config.gripper_finger_friction
            model.geom_condim[geom_id] = self.config.gripper_finger_condim
            # 提升法向接触刚度，减少夹持时缓慢下滑。
            model.geom_solref[geom_id] = [0.001, 1.0]
            model.geom_solimp[geom_id] = [0.999, 0.9999, 0.0001, 0.5, 2.0]
            updated += 1
        return updated

    def apply_joint_stability_defaults(self, model: mujoco.MjModel) -> None:
        for joint_id in range(model.njnt):
            if int(model.jnt_type[joint_id]) == int(mujoco.mjtJoint.mjJNT_FREE):
                continue
            dof_addr = model.jnt_dofadr[joint_id]
            model.dof_damping[dof_addr] = self.config.joint_damping
            model.dof_frictionloss[dof_addr] = self.config.joint_frictionloss
            model.dof_armature[dof_addr] = self.config.joint_armature

    def initialize_state(self, model: mujoco.MjModel, data: mujoco.MjData) -> int:
        if not self.config.gravity:
            model.opt.gravity[:] = 0.0
        disabled_geoms = 0
        if self.config.disable_world_contacts:
            disabled_geoms = self.disable_base_world_contacts(model)
        updated_finger_geoms = self.apply_gripper_contact_defaults(model)
        self.apply_joint_stability_defaults(model)
        # 使用模型默认初始位姿，保留 freejoint 物体（如 test_cube）的初始位置。
        data.qpos[:] = model.qpos0
        data.qvel[:] = 0.0
        data.ctrl[:] = 0.0
        if model.na:
            data.act[:] = 0.0
        mujoco.mj_forward(model, data)
        print(
            "gripper_contact_defaults="
            f"(updated_geoms={updated_finger_geoms}, friction={self.config.gripper_finger_friction}, "
            f"condim={self.config.gripper_finger_condim})"
        )
        return disabled_geoms

    def create(self) -> tuple[mujoco.MjModel, mujoco.MjData, Path, int, int]:
        urdf_path = self.build_temp_urdf()
        urdf_model = mujoco.MjModel.from_xml_path(str(urdf_path))
        actuator_count = self.add_actuators_to_mjcf(urdf_model)
        model = mujoco.MjModel.from_xml_path(str(self.temp_mjcf_path))
        data = mujoco.MjData(model)
        disabled_geoms = self.initialize_state(model, data)
        return model, data, self.temp_mjcf_path, disabled_geoms, actuator_count

    def print_summary(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        model_path: Path,
        disabled_geoms: int,
        actuator_count: int,
    ) -> None:
        print("*" * 30)
        print(f"Loaded model: {model_path}")
        print(f"robot_name={self.config.robot_name}")
        print(f"nq={model.nq}, nv={model.nv}, nu={model.nu}")
        print(f"gravity={tuple(model.opt.gravity)}")
        print(f"temporary_actuators={actuator_count}")
        print(
            "stability_defaults="
            f"(gravity={self.config.gravity}, disable_world_contacts={self.config.disable_world_contacts}, "
            f"world_collision_keep_keywords={self.config.world_collision_keep_keywords}, "
            f"disabled_geoms={disabled_geoms}, joint_damping={self.config.joint_damping}, "
            f"joint_frictionloss={self.config.joint_frictionloss}, joint_armature={self.config.joint_armature})"
        )
        print(f"initial_contacts={data.ncon}")
        print(
            "support_plane="
            f"(enabled={self.config.enable_support_plane}, z={self.config.support_plane_z}, "
            f"thickness={self.config.support_plane_thickness}, "
            f"friction={self.config.support_plane_friction}, condim={self.config.support_plane_condim})"
        )
        if self.config.enable_test_cube:
            print(
                "test_cube="
                f"(size={self.config.test_cube_size}m, pos={self.config.test_cube_pos}, "
                f"mass={self.config.test_cube_mass}kg, friction={self.config.test_cube_friction}, "
                f"condim={self.config.test_cube_condim})"
            )
        control_mode = (
            "gui_sliders" if self.config.enable_gui_control else "ros2_topics"
        )
        print(f"control_mode={control_mode}")
        if not self.config.enable_gui_control:
            print(
                "ros2_topics="
                f"(joint_cmd={self.topic_config.joint_cmd_topic}, "
                f"gripper_cmd={self.topic_config.gripper_cmd_topic}, "
                f"joint_states={self.topic_config.joint_states_topic}, "
                f"gripper_states={self.topic_config.gripper_states_topic})"
            )
        print("*" * 30)

    def _require_joint_id(self, model: mujoco.MjModel, joint_name: str) -> int:
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
        if joint_id < 0:
            raise KeyError(f"Joint not found in model: {joint_name}")
        return joint_id

    def _joint_name_to_actuator_map(self, model: mujoco.MjModel) -> dict[str, int]:
        mapping: dict[str, int] = {}
        for actuator_id in range(model.nu):
            joint_id = int(model.actuator_trnid[actuator_id][0])
            if joint_id < 0:
                continue
            joint_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
            if not joint_name:
                continue
            mapping[joint_name] = actuator_id
        return mapping

    def _joint_names_to_qpos_indices(
        self, model: mujoco.MjModel, joint_names: list[str]
    ) -> list[int]:
        indices: list[int] = []
        for joint_name in joint_names:
            joint_id = self._require_joint_id(model, joint_name)
            indices.append(int(model.jnt_qposadr[joint_id]))
        return indices

    def _joint_names_to_actuator_indices(
        self,
        joint_to_actuator: dict[str, int],
        joint_names: list[str],
    ) -> list[int]:
        indices: list[int] = []
        for joint_name in joint_names:
            if joint_name not in joint_to_actuator:
                raise KeyError(f"Actuator not found for joint: {joint_name}")
            indices.append(joint_to_actuator[joint_name])
        return indices

    def _arm_joint_names(self) -> list[str]:
        return [f"left_joint{i}" for i in range(1, 7)] + [
            f"right_joint{i}" for i in range(1, 7)
        ]

    def _so101_arm_joint_names(self) -> list[str]:
        return ["Rotation", "Pitch", "Elbow", "Wrist_Pitch", "Wrist_Roll"]

    def _left_gripper_joint_names(self) -> list[str]:
        return [
            "left_gripper_left_finger_joint",
            "left_gripper_right_finger_joint",
        ]

    def _right_gripper_joint_names(self) -> list[str]:
        return [
            "right_gripper_left_finger_joint",
            "right_gripper_right_finger_joint",
        ]

    def run_viewer(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        import mujoco.viewer

        # GUI 控制模式统一走 MuJoCo 原生交互界面。
        # 这样 SO101 在还没接 ROS2/HAL 之前，也能先验证 URDF 导入和关节控制。
        if self.config.enable_gui_control:
            mujoco.viewer.launch(model, data)
            return

        # 夹爪命令语义按机器人分叉：
        # Airbot 是双侧 opening，SO101 是单夹爪 opening。
        if self._is_airbot_play_dual():
            arm_joint_names = self.config.joint_names
            left_gripper_joint_names = self._left_gripper_joint_names()
            right_gripper_joint_names = self._right_gripper_joint_names()
        elif self._is_so101():
            arm_joint_names = self.config.joint_names
            gripper_joint_names = ["Jaw"]
        else:
            raise ValueError(f"Unsupported robot_name: {self.config.robot_name}")

        joint_to_actuator = self._joint_name_to_actuator_map(model)
        arm_actuator_indices = self._joint_names_to_actuator_indices(
            joint_to_actuator, arm_joint_names
        )

        arm_qpos_indices = self._joint_names_to_qpos_indices(model, arm_joint_names)
        if self._is_airbot_play_dual():
            left_gripper_actuator_indices = self._joint_names_to_actuator_indices(
                joint_to_actuator, left_gripper_joint_names
            )
            right_gripper_actuator_indices = self._joint_names_to_actuator_indices(
                joint_to_actuator, right_gripper_joint_names
            )
            left_gripper_qpos_indices = self._joint_names_to_qpos_indices(
                model, left_gripper_joint_names
            )
            right_gripper_qpos_indices = self._joint_names_to_qpos_indices(
                model, right_gripper_joint_names
            )
        elif self._is_so101():
            gripper_actuator_indices = self._joint_names_to_actuator_indices(
                joint_to_actuator, gripper_joint_names
            )
            gripper_qpos_indices = self._joint_names_to_qpos_indices(
                model, gripper_joint_names
            )
        else:
            raise ValueError(f"Unsupported robot_name: {self.config.robot_name}")
        ros2_interface = None
        if not self.config.enable_gui_control:
            from ros2_interface import MuJoCoRos2Interface

            ros2_interface = MuJoCoRos2Interface(
                topic_config=self.topic_config,
            )

        try:
            with mujoco.viewer.launch_passive(model, data) as viewer:
                while viewer.is_running():
                    if ros2_interface is not None:
                        ros2_interface.spin_once()

                        joint_cmd = ros2_interface.get_latest_joint_cmd()
                        for index, actuator_id in enumerate(arm_actuator_indices):
                            data.ctrl[actuator_id] = joint_cmd[index]

                        gripper_cmd = ros2_interface.get_latest_gripper_cmd()
                        if self._is_airbot_play_dual():
                            left_opening, right_opening = gripper_cmd
                            left_per_finger_opening = 0.5 * left_opening
                            right_per_finger_opening = 0.5 * right_opening
                            for actuator_id in left_gripper_actuator_indices:
                                data.ctrl[actuator_id] = left_per_finger_opening
                            for actuator_id in right_gripper_actuator_indices:
                                data.ctrl[actuator_id] = right_per_finger_opening
                        elif self._is_so101():
                            data.ctrl[gripper_actuator_indices[0]] = gripper_cmd[0]
                        else:
                            raise ValueError(
                                f"Unsupported robot_name: {self.config.robot_name}"
                            )

                    mujoco.mj_step(model, data)

                    if ros2_interface is not None:
                        joint_states = [
                            float(data.qpos[index]) for index in arm_qpos_indices
                        ]
                        ros2_interface.publish_joint_states(joint_states)
                        if self._is_airbot_play_dual():
                            ros2_interface.publish_gripper_states(
                                [
                                    float(
                                        sum(
                                            data.qpos[index]
                                            for index in left_gripper_qpos_indices
                                        )
                                    ),
                                    float(
                                        sum(
                                            data.qpos[index]
                                            for index in right_gripper_qpos_indices
                                        )
                                    ),
                                ]
                            )
                        elif self._is_so101():
                            ros2_interface.publish_gripper_states(
                                [float(data.qpos[gripper_qpos_indices[0]])]
                            )
                        else:
                            raise ValueError(
                                f"Unsupported robot_name: {self.config.robot_name}"
                            )

                    viewer.sync()
        finally:
            if ros2_interface is not None:
                ros2_interface.close()

    def run(self) -> None:
        model, data, model_path, disabled_geoms, actuator_count = self.create()
        self.print_summary(model, data, model_path, disabled_geoms, actuator_count)
        self.run_viewer(model, data)
