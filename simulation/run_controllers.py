"""Headless runs of the two Lab 4 controllers, completed as the handout's TODOs specify.

Usage: run_controllers.py <lab4 dir> <out.npz> <vel|force> [omega=..] [T=..] [traj=circle|eight] [gravity=0|1] [push=N] [tpush=s] [cx=..] [cz=..] [r=..] [seed=1|2|3]
Helper functions are imported from the lab's own files, so the maths is the lab's.
"""
import importlib.util, os, sys, time
import numpy as np
import mujoco as mj

lab, out, mode = sys.argv[1:4]
opt = dict(a.split("=") for a in sys.argv[4:])
os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)


def load(name):
    spec = importlib.util.spec_from_file_location(name, f"{lab}/{name}.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def angle(Ra, Rb):
    return np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1)))


center = np.array([float(opt.get("cx", 0.0)), 0.0, float(opt.get("cz", 0.8))])
radius = float(opt.get("r", 0.4))
log = {k: [] for k in ("t", "p", "pd", "ang", "q", "qd", "tau", "cond")}


def rec(t, p, pd, ang, q, qd, tau, J):
    s = np.linalg.svd(J, compute_uv=False)
    for k, v in zip(log, (t, p, pd, ang, q, qd, tau, s[0] / max(s[-1], 1e-12))):
        log[k].append(np.array(v, dtype=float))


wall = time.time()
if mode == "vel":
    L = load("kuka_vel_ctrl")
    model = mj.MjModel.from_xml_path(f"{lab}/scene.xml")
    data = mj.MjData(model)
    if "seed" in opt:  # start 0.001 rad (std) away from q = 0
        data.qpos[:] = np.random.default_rng(int(opt["seed"])).normal(0, 1e-3, model.nv)
    site = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SITE, "attachment_site")
    dt = model.opt.timestep
    Kp = np.diag([3, 3, 3, 2, 2, 2.0])
    Ki = np.diag([0.1, 0.1, 0.1, 0.05, 0.05, 0.05])
    omega = float(opt.get("omega", 0.15))
    T = float(opt.get("T", 2 * 2 * np.pi / omega))
    R_des, integ, t = np.eye(3), np.zeros(6), 0.0
    for i in range(int(T / dt)):
        if opt.get("traj", "circle") == "eight":
            pd, R_des, Vd = L.eight_figure(t, omega, center[2], R_des)
        else:
            pd, R_des, Vd = L.circle_traj(t, center, radius, omega, R_des)
        p = data.site_xpos[site].copy()
        R = data.site_xmat[site].reshape(3, 3).copy()
        Xe = L.task_space_error(p, R, pd, R_des)
        integ += Xe * dt
        V = Vd + Kp @ Xe + Ki @ integ
        jp, jr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
        mj.mj_jacSite(model, data, jp, jr, site)
        J = np.vstack((jp, jr))
        qdot = np.linalg.pinv(J) @ V
        n = np.linalg.norm(qdot, ord=np.inf)
        if n > 1.0:
            qdot *= 1.0 / n
        if i % 10 == 0:
            rec(t, p, pd, angle(R, R_des), data.qpos, qdot, np.zeros(model.nv), J)
        data.qpos[:] += qdot * dt
        data.qvel[:] = qdot
        mj.mj_forward(model, data)
        t += dt
else:
    L = load("kuka_force_ctrl")
    model = mj.MjModel.from_xml_path(f"{lab}/scene_motor.xml")
    data = mj.MjData(model)
    if "seed" in opt:  # start 0.001 rad (std) away from q = 0
        data.qpos[:] = np.random.default_rng(int(opt["seed"])).normal(0, 1e-3, model.nv)
    site = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SITE, "attachment_site")
    body = model.site_bodyid[site]
    kp = 5.0
    Kp, Kd = kp * np.eye(6), 2 * np.sqrt(kp) * np.eye(6)
    qmin, qmax = model.jnt_range[:, 0].copy(), model.jnt_range[:, 1].copy()
    q_ref = 0.5 * (qmin + qmax)
    Kpn = 5.0
    Kdn = 2 * np.sqrt(Kpn)
    Minv = np.zeros((model.nv, model.nv))
    mj.mj_forward(model, data)
    R_d = data.site_xmat[site].reshape(3, 3).copy()
    x0 = data.site_xpos[site].copy()
    omega = float(opt.get("omega", 0.1))
    T = float(opt.get("T", 2 * 2 * np.pi / omega))
    grav, push = int(opt.get("gravity", 1)), float(opt.get("push", 0))
    tp = float(opt.get("tpush", 30))
    for i in range(int(T / model.opt.timestep)):
        t = data.time
        xd, vd = L.circle_traj(t, center, radius, omega, center[2], x0, 0.0, 3.0)
        x = data.site_xpos[site].copy()
        R = data.site_xmat[site].reshape(3, 3).copy()
        jp, jr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
        mj.mj_jacSite(model, data, jp, jr, site)
        J = np.vstack([jp, jr])
        qd = data.qvel.copy()
        ex = np.concatenate([xd - x, L.orientation_error(R, R_d)])
        ev = np.concatenate([vd - jp @ qd, -jr @ qd])
        mj.mj_solveM(model, data, Minv, np.eye(model.nv))
        Mxi = J @ Minv @ J.T
        Mx = np.linalg.inv(Mxi) if abs(np.linalg.det(Mxi)) >= 1e-2 else np.linalg.pinv(Mxi, rcond=1e-2)
        F = Mx @ (Kp @ ex + Kd @ ev)
        tau = J.T @ F + (data.qfrc_bias.copy() if grav else 0)
        Jbar = Minv @ J.T @ Mx
        ddq = Kpn * (q_ref - data.qpos) - Kdn * data.qvel
        tau = tau + (np.eye(model.nv) - J.T @ Jbar.T) @ ddq
        data.ctrl[:] = tau
        if i % 10 == 0:
            rec(t, x, xd, angle(R, R_d), data.qpos, qd, tau, J)
        data.xfrc_applied[body, :3] = [0, 0, -push] if push and tp <= t < tp + 2 else 0
        mj.mj_step(model, data)

np.savez(out, **{k: np.array(v) for k, v in log.items()}, qmin=model.jnt_range[:, 0], qmax=model.jnt_range[:, 1],
         umax=model.actuator_ctrlrange[:, 1], omega=omega, dt=model.opt.timestep)
print(f"{out.split('/')[-1]}: {T:.1f}s sim in {time.time()-wall:.1f}s wall, dt={model.opt.timestep}")
