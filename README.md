# MuJoCo Airbot

Airbot Play 双臂机器人 + G2 夹爪的独立 MuJoCo 仿真环境，从 `robot_control` 中抽取，包含模型、网格和仿真器，不依赖 ROS2 即可运行。

## 三相机标定工位

[启动说明与验证步骤](bench/README.md) · [工位参数](bench/bench.json)

在 Linux 上运行 `pixi run -e web bench`，打开 http://127.0.0.1:18768/ 。此入口使用双臂标定、G2 夹爪和三个 D405 针孔视角。原生 MuJoCo 窗口仍用 `pixi run mujoco` 启动。

![AIRBOT 双臂工位](bench/preview.jpg)

## 目录

```text
simulators/
  run_simulator.py          # 启动入口
  config/airbot.yaml        # 模型、夹具、执行器和控制配置
  src/mujoco/
    core.py                 # URDF -> MJCF 转换与 MuJoCo 运行逻辑
    config.py               # 配置数据结构
    ros2_interface.py       # 可选的 ROS2 话题接口
src/robot_description/urdf/airbot_play/
  dual-arm-with-g2.urdf     # Airbot Play 双臂 + G2 夹爪
  meshes/                   # 机械臂、底座与夹爪网格
```

## 环境

使用 [Pixi](https://pixi.prefix.dev/)：

```bash
pixi install
pixi run mujoco
```

也可以使用自己的 Python 3.12 环境：

```bash
pip install "mujoco>=3.6,<4" pyyaml numpy
python simulators/run_simulator.py
```

## 使用

```bash
pixi run mujoco
# 等价于
python simulators/run_simulator.py --robot airbot
```

默认 `enable_gui_control: true`，打开 MuJoCo viewer 后可使用原生 GUI 控制关节，界面中也有测试方块。

viewer 鼠标扰动：

- 双击选中要操作的部件
- `Ctrl + Shift + 右键拖动`：对选中部件施加外力

## ROS2 话题控制（可选）

把 `simulators/config/airbot.yaml` 中的 `enable_gui_control` 改为 `false`，然后在已安装 ROS2（含 `rclpy` 和 `sensor_msgs`）的环境中启动。默认话题：

- `/mujoco_sim/joint_cmd`
- `/mujoco_sim/gripper_cmd`
- `/mujoco_sim/joint_states`
- `/mujoco_sim/gripper_states`

`joint_names` 和 `gripper_names` 也在 `airbot.yaml` 中配置。所有仿真参数（执行器增益、接触、支撑平面、测试方块等）都显式写在 YAML 中，修改后重启即可生效。

## 配置与模型

- `package_root` 指向 `src/robot_description`，URDF 中的 `package://robot_description/...` 网格路径由仿真器自动解析。
- 转换产物和压缩后的网格缓存在 `.temp/`（已加入 `.gitignore`）。
- 模型文件较大，首次加载会生成临时 MJCF。
