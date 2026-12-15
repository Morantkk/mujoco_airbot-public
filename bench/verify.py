from airbot import B, create, mj, np

m, d = create()
for i in range(3):
    c = m.cam(i)
    w, h = m.cam_resolution[i]
    f = m.cam_intrinsic[i] * np.tile(np.array([w, h]) / m.cam_sensorsize[i], 2)
    f[2:] = [w / 2 - f[2], h / 2 + f[3]]
    print(c.name, f)
    assert np.allclose(f, B["cameras"][c.name]["K"], atol=0.001)
goal = np.tile([*B["ready"], 0, 0], 2)
for _ in range(550):
    d.ctrl[:] += np.clip(goal - d.ctrl, -0.004, 0.004)
    mj.mj_step(m, d, nstep=10)
print("error", np.max(abs(d.qpos[:16] - goal)), d.qpos[:16])
assert np.max(abs(d.qpos[:16] - goal)) < B["tolerance"]
