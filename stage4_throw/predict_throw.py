"""
Stage 4 prediction without MATLAB: the baseline throw with joint-2 and joint-4 actuators,
ball release velocity and landing point.

What is simulated (same structure as Gen3_J24_act, written independently):
  robot   Kinova Gen3 URDF (analysis/gen3_kortex_novision.urdf) + 0.1 kg ball at end_effector_link
          until t_release_plan (2.1 s), the bare arm afterwards.  M(q) qdd + h(q, qd) = tau_applied
  CTC     tau_cmd = RNEA(robot_ctc, q, qd, a) + ctc_Jr .* a,  a = qdd_ref + Kp e + Kd ed,
          Kp = 100, Kd = 20 (Gen3_throw_baseline), robot_ctc knows the ball while it is held.
  joints 2 and 4 (actuator cases): the stage-2 actuator with j2_params() values
          iq_cmd = sat(tau_cmd / (s N Kt), +-Imax)
          FOC: PI (Kp = wc Lq, Ki = wc Rs) + decoupling + |v| <= Vmax (d priority) + anti-windup
          dq PMSM, motor shaft (Jm + J_WG) dwm/dt = Te - (s/N) tau_J,
          gear spring tau_J = Kg (s thm/N - q) + cg (s wm/N - qd),  start aligned (tau_J(0) = tau_cmd(0))
  other joints: tau_applied = tau_cmd (ideal torque, as in the Simulink models)
  ball    free flight from its release state (no drag), landing on the plane z = Z_FLOOR (robot base)
  options gear friction on the motor shaft (case["fric"]) and the drive's friction feed-forward (case["ff"]),
          off in the cases below; used by predict_friction.py and predict_gains.py

Cases (same names as stage4_throw/run_stage4_throw.m):
  ideal         every joint ideal torque, ctc_Jr = 0
  act24_jr      joints 2, 4 actuators, 24 V (Vmax 12.47 V), ctc_Jr(2) = ctc_Jr(4) = 0.249
  act24_nojr    same actuators, ctc_Jr = 0 (CTC does not know either rotor)
  act24_jr_18V  as act24_jr with an 18 V supply (Vmax 9.35 V): joint 4 needs ~9.4 V at the release speed

LIMITS: the URDF is a few % off MATLAB's loadrobot('kinovaGen3') in mass/inertia (joint-2 torque ~6 %
high, see analysis/joint_demand_throw.py); kinematics are the same. Treat the numbers as the expected
size of each effect, the MATLAB run (run_stage4_throw.m) gives the reported values.

Usage : python stage4_throw/predict_throw.py [dt]        (from the repository root, dt default 1e-5 s)
Output: stage4_throw/results/predict_throw.csv          one row per case
        stage4_throw/results/predict_throw_sensitivity.csv  landing shift per joint angle / speed error
        stage4_throw/results/predict_throw.png
Needs : numpy, scipy, pinocchio (pip install pin), matplotlib
"""
import math, os, sys, time
import numpy as np
import pinocchio as pin

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "analysis"))
import joint_demand_throw as jd          # read_input (MAT without MATLAB), URDF path, ball mass

OUT = os.path.join(ROOT, "stage4_throw", "results")
G = np.array([0.0, 0.0, -9.81])
Z_FLOOR = 0.0
KP, KD = 100.0, 20.0
ACT_JOINTS = (1, 3)                       # 0-based: joints 2 and 4


def params(vdc=24.0):
    """stage1_motor/j2_params.m (joint 4 uses the same: j4_params = j2_params)."""
    p = dict(pp=8, Rs=0.0935 / 2, Ls=0.123e-3 / 2, Jm=170e-7, JWG=0.079e-4, N=100, s=-1,
             Kg=1.4e4, zeta=0.05, Imax=20.9, Vdc=vdc)
    p["Kt"] = math.pi / (2 * math.sqrt(3)) * 0.0481
    p["psi"] = p["Kt"] / (1.5 * p["pp"])
    p["Vmax"] = 0.9 * vdc / math.sqrt(3)
    wc = 2 * math.pi * 1000
    p["Kpi"], p["Kii"] = wc * p["Ls"], wc * p["Rs"]
    p["Kaw"] = p["Kii"] / p["Kpi"]
    p["Jsh"] = p["Jm"] + p["JWG"]
    p["Jr"] = p["N"] ** 2 * p["Jsh"]
    p["cg"] = 2 * p["zeta"] * math.sqrt(p["Kg"] * p["Jr"])
    return p


def models():
    arm = pin.buildModelFromUrdf(jd.URDF)
    ball = pin.buildModelFromUrdf(jd.URDF)
    ee = ball.getFrameId("end_effector_link")
    f = ball.frames[ee]
    ball.inertias[f.parentJoint] += pin.Inertia(jd.BALL, f.placement.translation, np.zeros((3, 3)))
    return arm, ball, ee


def ee_state(model, data, ee, q, qd):
    pin.forwardKinematics(model, data, q, qd)
    pin.updateFramePlacements(model, data)
    v = pin.getFrameVelocity(model, data, ee, pin.LOCAL_WORLD_ALIGNED).linear
    return data.oMf[ee].translation.copy(), v.copy()


def landing(p, v, z=Z_FLOOR):
    """Ballistic flight from p, v to the plane z: flight time, landing point."""
    a = 0.5 * G[2]
    disc = v[2] ** 2 - 4 * a * (p[2] - z)
    tf = (-v[2] - math.sqrt(disc)) / (2 * a)
    return tf, p + v * tf + 0.5 * G * tf ** 2


def foc_motor(p, x, iq_cmd, wm):
    """FOC + dq PMSM derivatives. x = [id, iq, xd, xq]. Returns dx, Te, |v|, saturated flag."""
    i_d, i_q, xd, xq = x
    we = p["pp"] * wm
    ed, eq = -i_d, iq_cmd - i_q
    vd_raw = p["Kpi"] * ed + xd - we * p["Ls"] * i_q
    vq_raw = p["Kpi"] * eq + xq + we * (p["Ls"] * i_d + p["psi"])
    vd = min(max(vd_raw, -p["Vmax"]), p["Vmax"])
    room = math.sqrt(max(p["Vmax"] ** 2 - vd ** 2, 0.0))
    vq = min(max(vq_raw, -room), room)
    dxd = p["Kii"] * ed + p["Kaw"] * (vd - vd_raw)
    dxq = p["Kii"] * eq + p["Kaw"] * (vq - vq_raw)
    did = (vd - p["Rs"] * i_d + we * p["Ls"] * i_q) / p["Ls"]
    diq = (vq - p["Rs"] * i_q - we * p["Ls"] * i_d - we * p["psi"]) / p["Ls"]
    Te = 1.5 * p["pp"] * p["psi"] * i_q
    return np.array([did, diq, dxd, dxq]), Te, math.hypot(vd, vq), vq_raw > room + 1e-9 or vq_raw < -room - 1e-9


class Ref:
    """Linear interpolation of the 1 ms reference (Simulink From Workspace default)."""
    def __init__(self, t, q, qd, qdd):
        self.t0, self.dt, self.n = t[0], t[1] - t[0], len(t)
        self.y = np.hstack([q, qd, qdd])

    def __call__(self, t):
        s = (t - self.t0) / self.dt
        k = min(max(int(s), 0), self.n - 2)
        w = s - k
        y = (1 - w) * self.y[k] + w * self.y[k + 1]
        return y[:7], y[7:14], y[14:]


def simulate(case, t_in, q_in, qd_in, qdd_in, t_rel, dt=1e-5, t_end=2.6):
    arm, ball, ee = models()
    da, db = arm.createData(), ball.createData()
    ref = Ref(t_in, q_in, qd_in, qdd_in)
    act = case["act"]
    p = params(case.get("Vdc", 24.0))
    fr = {"T0": 0.0, "mu": 0.0, **case.get("fric", {})}    # gear friction at the motor shaft (predict_friction.py)
    ff = {"T0": 0.0, "mu": 0.0, **case.get("ff", {})}      # friction feed-forward the drive adds
    W_EPS = case.get("weps", 1.0)                            # rad/s (motor), smooth sign
    jr = np.zeros(7)
    if case.get("ctc_jr"):
        for j in ACT_JOINTS:
            jr[j] = p["Jr"]

    def ctc(t, q, qd):
        qr, qdr, qddr = ref(t)
        a = qddr + KP * (qr - q) + KD * (qdr - qd)
        m, d = (ball, db) if t < t_rel else (arm, da)
        return pin.rnea(m, d, q, qd, a) + jr * a

    # state: q(7) qd(7) + per actuator [id iq xd xq wm thm]
    q0 = np.zeros(7); qd0 = np.zeros(7)
    x = np.concatenate([q0, qd0, np.zeros(6 * len(ACT_JOINTS))])
    if act:
        tau0 = ctc(0.0, q0, qd0)
        for k, j in enumerate(ACT_JOINTS):
            o = 14 + 6 * k
            x[o + 4] = p["s"] * p["N"] * qd0[j]
            x[o + 5] = p["s"] * p["N"] * (q0[j] + tau0[j] / p["Kg"])

    def f(t, x, log=False):
        q, qd = x[:7], x[7:14]
        tcmd = ctc(t, q, qd)
        tau = tcmd.copy()
        dx = np.zeros_like(x)
        info = []
        if act:
            for k, j in enumerate(ACT_JOINTS):
                o = 14 + 6 * k
                wm, thm = x[o + 4], x[o + 5]
                tauJ = p["Kg"] * (p["s"] * thm / p["N"] - q[j]) + p["cg"] * (p["s"] * wm / p["N"] - qd[j])
                iq_raw = tcmd[j] / (p["s"] * p["N"] * p["Kt"])
                if ff["T0"] or ff["mu"]:     # drive's friction feed-forward: Te_ff = sgn(wm) (T0 + mu |tau_cmd| / N)
                    iq_raw += math.tanh(wm / W_EPS) * (ff["T0"] + ff["mu"] * abs(tcmd[j]) / p["N"]) / p["Kt"]
                iq_cmd = min(max(iq_raw, -p["Imax"]), p["Imax"])
                dfoc, Te, vmag, sat = foc_motor(p, x[o:o + 4], iq_cmd, wm)
                dx[o:o + 4] = dfoc
                tf = math.tanh(wm / W_EPS) * (fr["T0"] + fr["mu"] * abs(tauJ) / p["N"])
                dx[o + 4] = (Te - p["s"] / p["N"] * tauJ - tf) / p["Jsh"]
                dx[o + 5] = wm
                tau[j] = tauJ
                if log:
                    info += [iq_cmd, x[o + 1], vmag, float(sat), wm, tauJ, p["s"] * thm / p["N"] - q[j]]
        m, d = (ball, db) if t < t_rel else (arm, da)
        dx[:7] = qd
        dx[7:14] = pin.aba(m, d, q, qd, tau)
        if log:
            return dx, tcmd, tau, info
        return dx

    n = int(round(t_end / dt))
    every = max(1, int(round(1e-3 / dt)))
    T, Q, QD, TC, TA, INF = [], [], [], [], [], []
    rel = None
    tic = time.time()
    for i in range(n + 1):
        t = i * dt
        if i % every == 0:
            _, tcmd, tau, info = f(t, x, log=True)
            T.append(t); Q.append(x[:7].copy()); QD.append(x[7:14].copy())
            TC.append(tcmd); TA.append(tau); INF.append(info)
        if rel is None and t >= t_rel - 1e-12:
            rel = (x[:7].copy(), x[7:14].copy())
        if i == n:
            break
        k1 = f(t, x); k2 = f(t + dt / 2, x + dt / 2 * k1)
        k3 = f(t + dt / 2, x + dt / 2 * k2); k4 = f(t + dt, x + dt * k3)
        x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    T = np.array(T); Q = np.array(Q); QD = np.array(QD)
    TC = np.array(TC); TA = np.array(TA); INF = np.array(INF) if act else None
    pr, vr = ee_state(ball, db, ee, *rel)
    return dict(t=T, q=Q, qd=QD, tcmd=TC, tau=TA, info=INF, q_rel=rel[0], qd_rel=rel[1],
                p_rel=pr, v_rel=vr, runtime=time.time() - tic)


def sensitivity(q_rel, qd_rel):
    """Landing shift per 1 mrad joint angle error and per 1 % joint speed error at release."""
    arm, ball, ee = models(); d = ball.createData()
    p0, v0 = ee_state(ball, d, ee, q_rel, qd_rel)
    _, L0 = landing(p0, v0)
    rows = []
    for j in range(7):
        dq = np.zeros(7); dq[j] = 1e-3
        p1, v1 = ee_state(ball, d, ee, q_rel + dq, qd_rel)
        _, L1 = landing(p1, v1)
        dqd = np.zeros(7); dqd[j] = 0.01 * qd_rel[j]
        p2, v2 = ee_state(ball, d, ee, q_rel, qd_rel + dqd)
        _, L2 = landing(p2, v2)
        rows.append(dict(joint=j + 1, qd_release_rad_s=qd_rel[j],
                         dLandX_mm_per_mrad=1e3 * (L1[0] - L0[0]), dLandY_mm_per_mrad=1e3 * (L1[1] - L0[1]),
                         dLandX_mm_per_pct_speed=1e3 * (L2[0] - L0[0]),
                         dSpeed_pct_per_pct_speed=100 * (np.linalg.norm(v2) / np.linalg.norm(v0) - 1)))
    return rows


def write_csv(path, rows):
    keys = list(rows[0])
    with open(path, "w") as fh:
        fh.write(",".join(keys) + "\n")
        for r in rows:
            fh.write(",".join(r[k] if isinstance(r[k], str) else f"{r[k]:.6g}" for k in keys) + "\n")


def main():
    dt = float(sys.argv[1]) if len(sys.argv) > 1 else 1e-5
    os.makedirs(OUT, exist_ok=True)
    t, q, qd, qdd, t_rel = jd.read_input(jd.MAT)
    cases = [dict(tag="ideal", act=False, ctc_jr=False),
             dict(tag="act24_jr", act=True, ctc_jr=True),
             dict(tag="act24_nojr", act=True, ctc_jr=False),
             dict(tag="act24_jr_18V", act=True, ctc_jr=True, Vdc=18.0)]
    # plan: the commanded trajectory itself (what the throw was designed for)
    arm, ball, ee = models()
    k = int(round(t_rel / (t[1] - t[0])))
    pp, vp = ee_state(ball, ball.createData(), ee, q[k], qd[k])
    tfp, Lp = landing(pp, vp)
    rows = []
    R = {}

    def row(tag, pr, vr, extra):
        tf, L = landing(pr, vr)
        sp = np.linalg.norm(vr)
        r = dict(case=tag, rel_x_m=pr[0], rel_y_m=pr[1], rel_z_m=pr[2],
                 rel_vx_m_s=vr[0], rel_vy_m_s=vr[1], rel_vz_m_s=vr[2], rel_speed_m_s=sp,
                 rel_angle_deg=math.degrees(math.atan2(vr[2], math.hypot(vr[0], vr[1]))),
                 flight_s=tf, land_x_m=L[0], land_y_m=L[1],
                 dLand_vs_plan_mm=1e3 * np.linalg.norm(L[:2] - Lp[:2]))
        r.update(extra)
        return r

    nan = float("nan")
    rows.append(row("plan (q_cmd)", pp, vp, dict(dLand_vs_ideal_mm=nan, dSpeed_vs_ideal_pct=nan,
                    e2_rel_mrad=0, e4_rel_mrad=0, e6_rel_mrad=0, emax_throw_mrad=0,
                    J2_iq_peak_A=nan, J2_v_peak_V=nan, J4_iq_peak_A=nan, J4_v_peak_V=nan,
                    J4_vsat_ms=nan, J2_tauJ_peak_Nm=nan, J4_tauJ_peak_Nm=nan, runtime_s=0)))
    for c in cases:
        print(f"{c['tag']} ...", flush=True)
        r = simulate(c, t, q, qd, qdd, t_rel, dt)
        R[c["tag"]] = r
        Qref = np.column_stack([np.interp(r["t"], t, q[:, j]) for j in range(7)])
        e = Qref - r["q"]
        thr = (r["t"] >= 1.5) & (r["t"] <= t_rel + 1e-9)
        er = q[k] - r["q_rel"]
        ex = dict(e2_rel_mrad=1e3 * er[1], e4_rel_mrad=1e3 * er[3], e6_rel_mrad=1e3 * er[5],
                  emax_throw_mrad=1e3 * np.abs(e[thr]).max())
        if r["info"] is not None:
            I = r["info"]          # per actuator: iq_cmd iq |v| sat wm tauJ defl
            ex.update(J2_iq_peak_A=np.abs(I[:, 0]).max(), J2_v_peak_V=I[:, 2].max(),
                      J4_iq_peak_A=np.abs(I[:, 7]).max(), J4_v_peak_V=I[:, 9].max(),
                      J4_vsat_ms=I[:, 10].sum() * 1e3 * (r["t"][1] - r["t"][0]),
                      J2_tauJ_peak_Nm=np.abs(I[:, 5]).max(), J4_tauJ_peak_Nm=np.abs(I[:, 12]).max())
        else:
            ex.update(J2_iq_peak_A=nan, J2_v_peak_V=nan, J4_iq_peak_A=nan, J4_v_peak_V=nan,
                      J4_vsat_ms=nan, J2_tauJ_peak_Nm=nan, J4_tauJ_peak_Nm=nan)
        ex["runtime_s"] = r["runtime"]
        rows.append(row(c["tag"], r["p_rel"], r["v_rel"], ex))
    _, Li = landing(R["ideal"]["p_rel"], R["ideal"]["v_rel"])
    si = np.linalg.norm(R["ideal"]["v_rel"])
    for rr in rows[1:]:
        L = np.array([rr["land_x_m"], rr["land_y_m"]])
        rr["dLand_vs_ideal_mm"] = 1e3 * np.linalg.norm(L - Li[:2]) * (1 if L[0] >= Li[0] else -1)
        rr["dSpeed_vs_ideal_pct"] = 100 * (rr["rel_speed_m_s"] / si - 1)
    write_csv(os.path.join(OUT, "predict_throw.csv"), rows)
    sens = sensitivity(R["ideal"]["q_rel"], R["ideal"]["qd_rel"])
    write_csv(os.path.join(OUT, "predict_throw_sensitivity.csv"), sens)

    print(f"\nplan: release {pp.round(4)} m, {vp.round(4)} m/s, landing x {Lp[0]:.4f} m after {tfp:.3f} s")
    print("case            speed m/s  angle deg  land x m   dLand(ideal) mm  e2/e4/e6 at release mrad   "
          "J4 |v| peak V  J4 v-sat ms")
    for rr in rows:
        print(f"{rr['case']:15s} {rr['rel_speed_m_s']:9.4f}  {rr['rel_angle_deg']:8.3f}  {rr['land_x_m']:8.4f}  "
              f"{rr['dLand_vs_ideal_mm']:14.2f}   {rr['e2_rel_mrad']:6.3f} {rr['e4_rel_mrad']:6.3f} "
              f"{rr['e6_rel_mrad']:6.3f}   {rr['J4_v_peak_V']:12.2f}  {rr['J4_vsat_ms']:8.1f}")
    print("\nlanding shift per joint error at release:")
    for s in sens:
        if s["joint"] in (2, 4, 6):
            print(f"  joint {s['joint']}: {s['dLandX_mm_per_mrad']:.2f} mm per mrad, "
                  f"{s['dLandX_mm_per_pct_speed']:.1f} mm per 1 % speed")
    figure(R, t, q, t_rel)


def figure(R, t, q, t_rel):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    col = {"ideal": "#1f77b4", "act24_jr": "#ff7f0e", "act24_nojr": "#2ca02c", "act24_jr_18V": "#d62728"}
    fig, ax = plt.subplots(5, 1, figsize=(10, 13), sharex=False)
    for tag, r in R.items():
        Qref = np.column_stack([np.interp(r["t"], t, q[:, j]) for j in range(7)])
        e = 1e3 * (Qref - r["q"])
        ax[0].plot(r["t"], e[:, 1], color=col[tag], label=tag)
        ax[1].plot(r["t"], e[:, 3], color=col[tag], label=tag)
        if r["info"] is not None:
            ax[2].plot(r["t"], r["info"][:, 9], color=col[tag], label=tag)
            ax[3].plot(r["t"], r["info"][:, 8], color=col[tag], label=tag)
        p, v = r["p_rel"], r["v_rel"]
        tf, _ = landing(p, v)
        s = np.linspace(0, tf, 100)
        traj = p[None, :] + v[None, :] * s[:, None] + 0.5 * G[None, :] * s[:, None] ** 2
        ax[4].plot(traj[:, 0], traj[:, 2], color=col[tag], label=tag)
    for a in ax[:4]:
        a.axvline(t_rel, color="k", ls=":", lw=1); a.set_xlim(1.4, 2.6); a.grid(True)
    ax[0].set_ylabel("e2 (mrad)"); ax[1].set_ylabel("e4 (mrad)")
    ax[2].set_ylabel("joint-4 |v| (V)")
    ax[2].axhline(0.9 * 24 / math.sqrt(3), color="#ff7f0e", ls="--", lw=1)
    ax[2].axhline(0.9 * 18 / math.sqrt(3), color="#d62728", ls="--", lw=1)
    ax[3].set_ylabel("joint-4 iq (A)"); ax[3].set_xlabel("time (s)")
    ax[0].legend(loc="best", fontsize=8)
    ax[0].set_title("Throw with joint-2/4 actuators (Python prediction): tracking, joint-4 voltage, flight")
    ax[4].set_xlabel("x (m)"); ax[4].set_ylabel("z (m)  ball flight after release"); ax[4].grid(True)
    ax[4].set_xlim(-0.7, 2.1); ax[4].set_ylim(0, 1.5)
    ax[4].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "predict_throw.png"), dpi=120)


if __name__ == "__main__":
    main()
