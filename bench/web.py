import os

os.environ.setdefault("MUJOCO_GL", "egl")
from airbot import create, mj, np, B
import time, threading, viser

m, d = create()
port = int(os.environ.get("AIRBOT_PORT", "18768"))
server = viser.ViserServer(host="127.0.0.1", port=port)
if server.get_port() != port:
    raise RuntimeError(f"Port {port} unavailable")


@server.on_client_connect
def setup(client):
    client.camera.position = (1.64, -0.95, 1.03)
    client.camera.look_at = (0.08, 0, 0.12)
    client.camera.up_direction = (0, 0, 1)
    client.camera.fov = np.deg2rad(43)


nodes = {}
seen = set()
for i in range(m.ngeom):
    # URDF visual and collision meshes may occupy exactly the same space.
    key = (
        m.geom_bodyid[i],
        m.geom_dataid[i],
        *m.geom_size[i],
        *m.geom_pos[i],
        *m.geom_quat[i],
    )
    if key in seen:
        continue
    seen.add(key)
    args = dict(
        name=f"/Airbot/g{i}",
        position=d.geom_xpos[i].copy(),
        color=tuple(int(255 * x) for x in m.geom_rgba[i, :3]),
    )
    if m.geom_type[i] == mj.mjtGeom.mjGEOM_MESH:
        k = m.geom_dataid[i]
        a, b = m.mesh_vertadr[k], m.mesh_faceadr[k]
        node = server.scene.add_mesh_simple(
            **args,
            vertices=m.mesh_vert[a : a + m.mesh_vertnum[k]],
            faces=m.mesh_face[b : b + m.mesh_facenum[k]],
            flat_shading=False,
        )
    elif m.geom_type[i] == mj.mjtGeom.mjGEOM_SPHERE:
        node = server.scene.add_icosphere(**args, radius=float(m.geom_size[i, 0]))
    else:
        assert m.geom_type[i] == mj.mjtGeom.mjGEOM_BOX
        if m.geom(i).name == "support_plane":
            args["color"] = (57, 82, 94)
            args["position"][2] -= 0.002
        if m.body(m.geom_bodyid[i]).name == "test_cube":
            args["color"] = (255, 146, 43)
        node = server.scene.add_box(**args, dimensions=tuple(m.geom_size[i] * 2))
    nodes[i] = node

gui = server.gui
gui.add_markdown("### 04 · AIRBOT Play / G2\n双臂仿真 · 角度 ° · 夹爪开度 mm")
labels = {"顶视": "top", "左腕": "wrist_left", "右腕": "wrist_right"}
source = gui.add_dropdown("D405 · 针孔预览", options=["关闭", *labels])
image = gui.add_image(
    np.zeros((180, 320, 3), dtype=np.uint8), label="D405", visible=False
)
renderers = {}


def preview():
    name = labels.get(source.value)
    image.visible = bool(name)
    if not name:
        return
    w, h = map(int, m.cam_resolution[m.camera(name).id])
    if (w, h) not in renderers:
        renderers[w, h] = mj.Renderer(m, h, w)
    r = renderers[w, h]
    r.update_scene(d, camera=name)
    image.image = r.render()


overview = gui.add_button("返回双臂全景")


@overview.on_click
def back(event):
    setup(event.client)
    source.value = "关闭"


ready = gui.add_button("双臂预备姿态")
paused = gui.add_checkbox("暂停", False)
reset = gui.add_button("复位双臂与方块")
pending = threading.Event()
controls = {}
for prefix, label in [("left", "左臂"), ("right", "右臂")]:
    with gui.add_folder(label, expand_by_default=prefix == "left"):
        for j in range(1, 7):
            idx = m.actuator(f"{prefix}_joint{j}_position").id
            lo, hi = np.rad2deg(m.actuator_ctrlrange[idx])
            controls[idx] = gui.add_slider(
                f"J{j}", min=float(lo), max=float(hi), step=0.01, initial_value=0.0
            )
        slide = gui.add_slider(
            "G2 开度", min=0.0, max=72.0, step=0.2, initial_value=0.0
        )
        for side in ("left", "right"):
            controls[
                m.actuator(f"{prefix}_gripper_{side}_finger_joint_position").id
            ] = slide


@ready.on_click
def prepare(event):
    for side in ("left", "right"):
        for j, angle in enumerate(B["ready"], 1):
            controls[m.actuator(f"{side}_joint{j}_position").id].value = float(
                np.rad2deg(angle)
            )


@reset.on_click
def restore(event):
    for u in controls.values():
        u.value = 0
    pending.set()


def draw():
    with server.atomic():
        for i, node in nodes.items():
            q = np.empty(4)
            mj.mju_mat2Quat(q, d.geom_xmat[i])
            node.wxyz = q
            if m.geom(i).name != "support_plane":
                node.position = d.geom_xpos[i].copy()


initial = d.qpos.copy()
draw()
dt = m.opt.timestep
hz = np.array(B["hz"])
phase = np.ones(3)
target = np.zeros(m.nu)
cmd = target.copy()
arm = m.jnt_type[m.actuator_trnid[:, 0]] == mj.mjtJoint.mjJNT_HINGE
last_preview = 0
while True:
    start = time.monotonic()
    if pending.is_set():
        pending.clear()
        mj.mj_resetData(m, d)
        d.qpos[:] = initial
        cmd.fill(0)
        target.fill(0)
        phase.fill(1)
        mj.mj_forward(m, d)
        draw()
    if not paused.value:
        for _ in range(15):
            if phase[0] >= 1:
                for i, u in controls.items():
                    target[i] = (
                        np.deg2rad(u.value)
                        if arm[i]
                        else u.value
                        / 2000
                        * (-1 if m.actuator_ctrlrange[i, 0] < 0 else 1)
                    )
            if phase[1] >= 1:
                limit = B["velocity"] / hz[1]
                cmd[arm] += np.clip((target - cmd)[arm], -limit, limit)
                cmd[~arm] = target[~arm]
            if phase[2] >= 1:
                d.ctrl[:] = cmd
            phase %= 1
            phase += dt * hz
            mj.mj_step(m, d)
        mj.mj_forward(m, d)
        draw()
    if start - last_preview > 0.2:
        last_preview = start
        try:
            preview()
        except Exception:
            import traceback

            traceback.print_exc()
            source.value = "关闭"
    time.sleep(max(0.001, 15 * dt - (time.monotonic() - start)))
