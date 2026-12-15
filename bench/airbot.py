from pathlib import Path
import json, sys, xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "simulators"))
from run_simulator import MuJoCoSim, load_config, resolve_config_path

B = json.loads((ROOT / "bench.json").read_text())
T = {k: np.array(v) for k, v in B["transforms"].items()}


def fmt(v):
    return " ".join(map(str, v))


class AirbotD405(MuJoCoSim):
    def build_temp_urdf(self):
        path = super().build_temp_urdf()
        tree = ET.parse(path)

        def origin(name):
            return tree.find(f"joint[@name='{name}_joint']/origin")

        origin("front_table_panel").set("xyz", ".6 0 -.005")
        origin("dual_base_hollow_frame").set("xyz", "-.015 .008 -.042")
        for side in ["left", "right"]:
            M = T[f"world_from_{side}_arm"]
            r = M[:3, :3]
            origin(side + "_mount").attrib.update(
                xyz=fmt(M[:3, 3]),
                rpy=fmt(
                    [
                        np.arctan2(r[2, 1], r[2, 2]),
                        np.arcsin(-r[2, 0]),
                        np.arctan2(r[1, 0], r[0, 0]),
                    ]
                ),
            )
            for i, limits in enumerate(B["limits"], 1):
                tree.find(f"joint[@name='{side}_joint{i}']/limit").attrib.update(
                    lower=str(limits[0]),
                    upper=str(limits[1]),
                    velocity=str(B["velocity"]),
                )
            finger = tree.find(f"joint[@name='{side}_gripper_right_finger_joint']")
            finger.find("axis").set("xyz", "0 0 -1")
            finger.find("limit").attrib.update(lower="-0.0366", upper="0")
        tree.write(path)
        return path

    def add_actuators_to_mjcf(self, model):
        n = super().add_actuators_to_mjcf(model)
        tree = ET.parse(self.temp_mjcf_path)
        root = tree.getroot()
        for a in root.findall("actuator/position"):
            j = a.get("joint")
            if "finger" in j:
                a.attrib.update(kp="200", kv="5")
            else:
                i = int(j[-1]) - 1
                a.attrib.update(kp=str(B["kp"][i]), kv=str(B["kd"][i]))
        visual = root.find("visual")
        if visual is None:
            visual = ET.SubElement(root, "visual")
        glob = visual.find("global")
        if glob is None:
            glob = ET.SubElement(visual, "global")
        glob.attrib.update(offwidth="1280", offheight="720")
        world = root.find("worldbody")
        ET.SubElement(
            world,
            "light",
            pos=".4 0 1.7",
            dir="0 0 -1",
            cutoff="75",
            ambient=".38 .38 .38",
            diffuse=".65 .65 .65",
            specular=".08 .08 .08",
            castshadow="false",
        )
        root.find(".//body[@name='test_cube']/geom").set("rgba", "1 .55 .09 1")
        for body in world.iter("body"):
            if body.get("name", "").startswith(("left_", "right_")):
                body.set("gravcomp", "1")
        for g in world.iter("geom"):
            if g.get("type") == "box" and float(g.get("size").split()[0]) > 0.49:
                g.set("rgba", ".025 .49 .45 1")
                g.attrib.update(
                    priority="1",
                    solref=".005 1",
                    solimp=".99 .999 .001",
                    friction="2 .05 .005",
                    condim="6",
                )

        def box(p, pos, size, color=".35 .39 .43 1"):
            ET.SubElement(
                p,
                "geom",
                type="box",
                pos=pos,
                size=size,
                rgba=color,
                contype="0",
                conaffinity="0",
                mass="0",
            )

        box(world, "-.098 .023 .245", ".016 .016 .267")
        box(world, "-.108 .023 .523", ".012 .017 .016")
        for name, cam in B["cameras"].items():
            parent = world
            if name != "top":
                side = name.split("_")[1]
                parent = world.find(f".//body[@name='{side}_link6']")
                # Approximate wrist bracket on the back of the optical housing.
                box(parent, "-.007 -.050 .106", ".012 .026 .006")
                for site, z in [("tcp", 0), ("grasp", 0.2265)]:
                    ET.SubElement(
                        parent,
                        "site",
                        name=f"{side}_{site}_site",
                        pos=f"0 0 {z}",
                        size=".001",
                        rgba="0 0 0 0",
                    )
            ET.SubElement(parent, "camera", **cam["xml"])
            # Visual-only case behind the optical plane, without added inertia.
            head = ET.SubElement(
                parent,
                "body",
                name="case_" + name,
                pos=cam["xml"]["pos"],
                quat=cam["xml"]["quat"],
            )
            box(head, "0 0 .014", ".021 .021 .0115", ".8 .82 .84 1")
            box(head, "0 0 .002", ".020 .011 .0005", ".025 .04 .06 1")
            for x in (-0.009, 0.009):
                box(head, f"{x} 0 .001", ".004 .004 .0005", ".12 .35 .48 1")
        tree.write(self.temp_mjcf_path)
        return n


def create():
    cfg = load_config(resolve_config_path("airbot"))
    cfg.temp_dir = ROOT.parent / ".temp-bench"
    cfg.enable_support_plane = False
    cfg.test_cube_pos = [0.45, 0, 0.016]
    sim = AirbotD405(cfg)
    m, d, *_ = sim.create()
    return m, d


if __name__ == "__main__":
    m, d = create()
    print(m.ncam, m.nu, m.opt.timestep)
    assert m.ncam == 3 and m.nu == 16
    for i in (0, 8):
        d.ctrl[i : i + 8] = [0.1, 0, 0, 0, 0, 0, 0.036, -0.036]
    mj.mj_step(m, d, nstep=1000)
    mj.mj_forward(m, d)
    print(d.qpos.round(5))
    for name in B["cameras"]:
        c = d.cam(name)
        R = c.xmat.reshape(3, 3) @ np.diag([1, -1, -1])
        if name == "top":
            M = T["world_from_top_optical"]
        else:
            side = name.split("_")[1]
            b = d.body(side + "_link6")
            M = np.eye(4)
            M[:3, :3] = b.xmat.reshape(3, 3)
            M[:3, 3] = b.xpos
            M = M @ T[f"{side}_link_6_from_{name}_optical"]
        assert np.allclose(c.xpos, M[:3, 3], atol=1e-7) and np.allclose(
            R, M[:3, :3], atol=1e-7
        )
    assert np.isfinite(d.qpos).all() and not any(w.number for w in d.warning)
    assert abs(d.qpos[18] - 0.015) < 0.001 and np.allclose(
        d.qpos[:16], d.ctrl, atol=B["tolerance"]
    )
