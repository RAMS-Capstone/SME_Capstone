"""
Ball-mass change: how big is the problem when the controller does not know the ball, and does
identifying the ball from the wind-up fix it?  Python prediction (ideal joint torque, no actuators).

Method (the same steps as run_stage4_payload_id.m):
  1  run A: real ball m, CTC still assumes the nominal 0.1 kg  -> landing error "unknown"
  2  identify the ball from run A's wind-up (t = 0.05 .. 1.45 s, before the throw starts at 1.5 s):
        tau_meas(t) = tau_arm(q, qd, qdd) + m * phi(q, qd, qdd)
        tau_arm = inverse dynamics of the arm without the ball,
        phi     = inverse dynamics with a 1 kg ball minus without (the ball part is linear in m,
                  its inertia 1.6e-4*m kg m^2 too),
        q, qd logged, qdd = central difference of logged qd, tau_meas = joint torque (Gen3 has a torque
        sensor in every joint; here the applied torque, optionally with a sensor gain error)
     least squares over all joints and samples -> m_hat
  3  run B: CTC uses m_hat -> landing error "identified"
  reference: run C with the CTC knowing m exactly. Landing errors are to run C.
  Torque-sensor gain error: tau_meas_j = g_j * tau_j, g_j = 1 +- 5 % per joint, 10 random draws (seed 1).
     plain : fit m only (the gain error times the whole arm torque goes into m_hat)
     tare  : first the same motion with an EMPTY hand (CTC knows it is empty); its measured torque gives one
             gain a_j per joint (tau_meas = a_j * tau_arm_model); the ball run is divided by a_j, then m is
             fitted. a_j also absorbs a per-joint arm-model scale error.
     For each estimator the smallest and largest m_hat of the 10 draws are run again (run B).
Usage : python stage4_throw/predict_payload_id.py      (from the repository root)
Output: stage4_throw/results/predict_payload_id.csv
Needs : numpy, scipy, pinocchio
"""
import math, os, sys
import numpy as np
import pinocchio as pin

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "analysis")); sys.path.insert(0, os.path.join(ROOT, "stage4_throw"))
import joint_demand_throw as jd
from predict_throw import Ref, ee_state, landing, KP, KD, OUT

M_NOM = 0.1
I_PER_KG = 1.6e-4
WIND = (0.05, 1.45)


def model_with_ball(m):
    mdl = pin.buildModelFromUrdf(jd.URDF)
    ee = mdl.getFrameId("end_effector_link")
    f = mdl.frames[ee]
    if m > 0:
        mdl.inertias[f.parentJoint] += pin.Inertia(m, f.placement.translation, I_PER_KG * m * np.eye(3))
    return mdl, ee


def simulate(m_real, m_ctc, ref, t_rel, dt=2e-4, t_end=2.2):
    plant, ee = model_with_ball(m_real); ctcm, _ = model_with_ball(m_ctc); arm, _ = model_with_ball(0)
    dp, dc, da = plant.createData(), ctcm.createData(), arm.createData()

    def f(t, x):
        q, qd = x[:7], x[7:]
        qr, qdr, qddr = ref(t)
        a = qddr + KP * (qr - q) + KD * (qdr - qd)
        held = t < t_rel
        tau = pin.rnea(ctcm if held else arm, dc if held else da, q, qd, a)
        acc = pin.aba(plant if held else arm, dp if held else da, q, qd, tau)
        return np.concatenate([qd, acc]), tau

    x = np.zeros(14); T, Q, QD, TAU = [], [], [], []
    rel = None
    n = int(round(t_end / dt)); every = int(round(1e-3 / dt))
    for i in range(n + 1):
        t = i * dt
        if i % every == 0:
            _, tau = f(t, x); T.append(t); Q.append(x[:7].copy()); QD.append(x[7:].copy()); TAU.append(tau)
        if rel is None and t >= t_rel - 1e-12:
            rel = (x[:7].copy(), x[7:].copy())
        if i == n: break
        k1 = f(t, x)[0]; k2 = f(t + dt / 2, x + dt / 2 * k1)[0]
        k3 = f(t + dt / 2, x + dt / 2 * k2)[0]; k4 = f(t + dt, x + dt * k3)[0]
        x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    p, v = ee_state(plant, plant.createData(), ee, *rel)
    _, L = landing(p, v)
    return dict(t=np.array(T), q=np.array(Q), qd=np.array(QD), tau=np.array(TAU), land=L,
                speed=np.linalg.norm(v), angle=math.degrees(math.atan2(v[2], math.hypot(v[0], v[1]))))


def regressors(r):
    """tau_arm and phi (unit-ball part) at the logged wind-up samples, shape (n, 7) each."""
    arm, _ = model_with_ball(0); one, _ = model_with_ball(1.0)
    da, d1 = arm.createData(), one.createData()
    t = r["t"]; k = np.where((t >= WIND[0]) & (t <= WIND[1]))[0]
    qdd = np.gradient(r["qd"], t, axis=0)
    A = np.array([pin.rnea(arm, da, r["q"][i], r["qd"][i], qdd[i]) for i in k])
    B = np.array([pin.rnea(one, d1, r["q"][i], r["qd"][i], qdd[i]) for i in k]) - A
    return A, B, r["tau"][k]


def identify(r, gain=None, tare=None):
    """m_hat by least squares over all joints and wind-up samples.
    gain : per-joint sensor gain (7,), tau_meas = gain * tau          (default 1: perfect sensor)
    tare : the empty-hand run of the same motion. Its measured torque calibrates one gain per joint
           (tau_meas_tare = a_j * tau_arm_model), and the ball run is divided by a_j before the fit."""
    g = np.ones(7) if gain is None else gain
    A, B, tau = regressors(r)
    Y = tau * g
    if tare is not None:
        At, _, taut = regressors(tare)
        a = np.sum(At * (taut * g), axis=0) / np.sum(At * At, axis=0)
        Y = Y / a
    return float(np.sum(B * (Y - A)) / np.sum(B * B))


def main():
    t, q, qd, qdd, t_rel = jd.read_input(jd.MAT)
    ref = Ref(t, q, qd, qdd)
    rng = np.random.default_rng(1)
    GAINS = 1 + rng.uniform(-0.05, 0.05, size=(10, 7))     # [A] +-5 % per-joint torque-sensor gain error
    tare = simulate(0.0, 0.0, ref, t_rel)                  # empty hand, same motion
    rows = []
    for m in (0.05, 0.1, 0.2, 0.5, 1.0):
        C = simulate(m, m, ref, t_rel)
        A = simulate(m, M_NOM, ref, t_rel)
        d = lambda r: 1e3 * (r["land"][0] - C["land"][0])
        mh = identify(A)
        B = simulate(m, mh, ref, t_rel)
        row = dict(ball_kg=m, land_x_known_m=C["land"][0], dLand_unknown_mm=d(A),
                   m_hat_kg=mh, dLand_identified_mm=d(B))
        for name, tr in (("plain", None), ("tare", tare)):
            est = [identify(A, gn, tr) for gn in GAINS]
            worst = [min(est), max(est)]
            dl = [d(simulate(m, me, ref, t_rel)) for me in worst]
            row[f"{name}_gainerr_m_hat_min_kg"] = worst[0]; row[f"{name}_gainerr_m_hat_max_kg"] = worst[1]
            row[f"{name}_gainerr_dLand_worst_mm"] = max(dl, key=abs)
        rows.append(row)
        print({k: round(float(v), 4) for k, v in row.items()}, flush=True)
    keys = list(rows[0])
    with open(os.path.join(OUT, "predict_payload_id.csv"), "w") as fh:
        fh.write(",".join(keys) + "\n")
        for r in rows: fh.write(",".join(f"{r[k]:.6g}" for k in keys) + "\n")


if __name__ == "__main__":
    main()
