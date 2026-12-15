# AIRBOT 双臂标定工位

## 启动

在仓库根目录执行以下命令。测试环境为 Linux x86_64、Python 3.12，离屏相机需要 EGL 或其他可用的 MuJoCo 渲染后端。

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r bench/requirements.txt
python bench/airbot.py
python bench/verify.py
python bench/web.py
```

也可用 Pixi 执行 `pixi run -e web bench-check` 和 `pixi run -e web bench`。requirements.txt 固定了测试环境的依赖版本，Pixi 根据版本范围解析。

打开 http://127.0.0.1:18768/ 。服务仅监听本机。远程使用时可在客户端执行 `ssh -N -L 18768:127.0.0.1:18768 user@host`。通过 AIRBOT_PORT 修改服务端口。所有连接共享控制状态和预览选择。

## 操作与验证

- 展开左右臂，设置六个关节的目标角度和 G2 开口（0 到 72 mm）。预备姿态从零位约需 8 秒仿真时间。复位直接恢复双臂与测试方块。
- 选择顶视、左腕或右腕查看针孔 RGB 预览。顶视为 1280 × 720，腕部为 640 × 480，约每秒更新 5 次。
- airbot.py 检查相机外参、夹爪和桌面接触。verify.py 通过焦距、主点和预备姿态误差检查标定。
- bench.json 保存 2026-12-11 的工位参数。矩阵采用米和列向量，从光学坐标系变换至父坐标系。xml 字段是对应的 MuJoCo 相机配置。更新标定时同步修改两处并复测。

## 模型范围

沿用仓库 URDF 和网格，桌面高度为零，腕相机随第六连杆运动。生成文件保存在 .temp-bench/，与原生仿真独立。支架与相机外壳仅作显示。桌板尺寸沿用原模型，使用重力补偿和调整后的桌面接触参数。畸变系数仅存档，未模拟双目深度。控制目标按仿真时间以 30 Hz 读取、60 Hz 插值、100 Hz 保持，限速针对目标角。仅用于仿真。
