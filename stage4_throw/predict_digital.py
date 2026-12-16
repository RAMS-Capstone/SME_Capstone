"""
Stage 4 prediction without MATLAB: joint 6 gets its own small actuator, and the controllers become digital.

Same robot, CTC and actuator equations as predict_throw.py, with two additions:

  joint 6 actuator  maxon EC 32 flat 15 W 24 V + Harmonic Drive CSF-11-100 (stage1_motor/j6_params.m)
                    same blocks as joints 2 and 4, only the numbers change
  digital control   (the options of stage4_throw/build_stage4_digital.m)
    CTC       runs every Ts_ctc = 1 ms. It reads the joint encoders (angle quantized to 2*pi/2^enc_bits),
              estimates the speed by a backward difference of two encoder readings, and its torque is
              applied one sample later (computation delay):  tau(t) = CTC(t_{k-1}) for t_k <= t < t_{k+1}
    FOC       (dig_all only) runs every Ts_i = 40 us (EPOS4 current loop 25 kHz): PI with forward-Euler
              integrator + back-calculation anti-windup, sampled currents and shaft speed. The inverter
              applies the voltage computed in the previous period for the whole period (PWM average value
              over one period, one-period delay)

Cases
  ideal         every joint ideal torque
  act24_jr      joints 2, 4 actuators (= predict_throw.py, for reference)
  act246_jr     joints 2, 4, 6 actuators, continuous-time CTC and FOC, ctc_Jr = [0 Jr2 0 Jr4 0 Jr6 0]
  dig_ctc       act246_jr + digital CTC (1 kHz, 18-bit joint encoders, 1-sample delay), FOC continuous
  dig_all       dig_ctc + digital FOC (25 kHz, PWM average voltage, 1-period delay)
  extra (separate effects, --extra):
  dig_ctc_noq   1 kHz + delay, exact angle (no quantization), speed still by backward difference
  dig_ctc_16b   as dig_ctc with 16-bit encoders,  dig_ctc_20b with 20-bit
  dig_ctc_vel   as dig_ctc, but the CTC gets the true joint speed sampled at t_k instead of the backward
                difference (as if a speed sensor or a good observer were used): separates the speed-estimate lag
                (backward difference = speed Ts/2 ago) from the sampling and computation delay

Usage : python stage4_throw/predict_digital.py [--extra] [dt]    (dt default 1e-5 s; Ts_i must be a multiple)
Output: stage4_throw/results/predict_digital.csv, predict_digital.png
"""
import math, os, sys, time
import numpy as np
import pinocchio as pin

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import predict_throw as pt               # params, models, ee_state, landing, Ref, foc_motor, jd
jd = pt.jd
OUT = pt.OUT
KP, KD = pt.KP, pt.KD
TS_CTC, TS_I, ENC_BITS = 1e-3, 40e-6, 18


def params6(vdc=24.0):
    """stage1_motor/j6_params.m: maxon EC 32 flat 15 W 24 V winding + HD CSF-11-100."""
    p = dict(pp=4, Rs=13.8 / 2, Ls=7.72e-3 / 2, Jm=35e-7, JWG=0.012e-4, N=100, s=-1,
             Kg=0.27e4, zeta=0.05, Vdc=vdc)
    p["Kt"] = math.pi / (2 * math.sqrt(3)) * 0.049
    p["psi"] = p["Kt"] / (1.5 * p["pp"])
    p["Imax"] = 2 * 2 / math.sqrt(3) * 0.5
    p["Vmax"] = 0.9 * vdc / math.sqrt(3)
    wc = 2 * math.pi * 1000
    p["Kpi"], p["Kii"] = wc * p["Ls"], wc * p["Rs"]
    p["Kaw"] = p["Kii"] / p["Kpi"]
    p["Jsh"] = p["Jm"] + p["JWG"]
    p["Jr"] = p["N"] ** 2 * p["Jsh"]
    p["cg"] = 2 * p["zeta"] * math.sqrt(p["Kg"] * p["Jr"])
    return p


def foc_step(p, xd, xq, i_d, i_q, iq_cmd, wm, ts):
    """One sample of the digital FOC (same equations as foc_motor). Returns vd, vq, |v|, sat, xd+, xq+."""
    we = p["pp"] * wm
    ed, eq = -i_d, iq_cmd - i_q
    vd_raw = p["Kpi"] * ed + xd - we * p["Ls"] * i_q
    vq_raw = p["Kpi"] * eq + xq + we * (p["Ls"] * i_d + p["psi"])
    vd = min(max(vd_raw, -p["Vmax"]), p["Vmax"])
    room = math.sqrt(max(p["Vmax"] ** 2 - vd ** 2, 0.0))
    vq = min(max(vq_raw, -room), room)
    xd += ts * (p["Kii"] * ed + p["Kaw"] * (vd - vd_raw))
    xq += ts * (p["Kii"] * eq + p["Kaw"] * (vq - vq_raw))
    return vd, vq, math.hypot(vd, vq), abs(vq - vq_raw) > 1e-9, xd, xq


def simulate(case, t_in, q_in, qd_in, qdd_in, t_rel, dt=1e-5, t_end=2.6):
    arm, ball, ee = pt.models()
    da, db = arm.createData(), ball.createData()
    ref = pt.Ref(t_in, q_in, qd_in, qdd_in)
    joints = case.get("joints", ())
    P = {1: pt.params(), 3: pt.params(), 5: params6()}
    dctc = case.get("dig_ctc", False)
    dfoc = case.get("dig_foc", False)
    bits = case.get("bits", ENC_BITS)
    qres = 2 * math.pi / 2 ** bits if bits else 0.0
    n_ctc = int(round(TS_CTC / dt)); n_i = int(round(TS_I / dt))
    assert abs(n_ctc * dt - TS_CTC) < 1e-12 and abs(n_i * dt - TS_I) < 1e-12, "dt must divide Ts_ctc and Ts_i"
    jr = np.zeros(7)
    if case.get("ctc_jr", True):
        for j in joints:
            jr[j] = P[j]["Jr"]

    def ctc(t, q, qd):
        qr, qdr, qddr = ref(t)
        a = qddr + KP * (qr - q) + KD * (qdr - qd)
        m, d = (ball, db) if t < t_rel else (arm, da)
        return pin.rnea(m, d, q, qd, a) + jr * a

    def enc(q):
        return np.round(q / qres) * qres if qres else q.copy()

    nj = len(joints)
    q0 = np.zeros(7); qd0 = np.zeros(7)
    x = np.concatenate([q0, qd0, np.zeros(6 * nj)])        # per actuator [id iq xd xq wm thm]
    tau0 = ctc(0.0, q0, qd0)
    for k, j in enumerate(joints):
        p, o = P[j], 14 + 6 * k
        x[o + 4] = p["s"] * p["N"] * qd0[j]
        x[o + 5] = p["s"] * p["N"] * (q0[j] + tau0[j] / p["Kg"])
    # digital states
    tau_hold = tau0.copy()                   # torque applied now (delay line output), starts at tau0
    tau_next = tau0.copy()                   # computed at the last sample, applied from the next one
    q_prev = enc(q0)
    v_hold = np.zeros((nj, 2)); v_next = np.zeros((nj, 2)); vmag = np.zeros(nj); vsat = np.zeros(nj)

    def iq_command(p, tc):
        return min(max(tc / (p["s"] * p["N"] * p["Kt"]), -p["Imax"]), p["Imax"])

    def f(t, x, tcmd, log=False):
        q, qd = x[:7], x[7:14]
        tau = tcmd.copy()
        dx = np.zeros_like(x)
        info = []
        for k, j in enumerate(joints):
            p, o = P[j], 14 + 6 * k
            wm, thm = x[o + 4], x[o + 5]
            tauJ = p["Kg"] * (p["s"] * thm / p["N"] - q[j]) + p["cg"] * (p["s"] * wm / p["N"] - qd[j])
            iq_cmd = iq_command(p, tcmd[j])
            if dfoc:
                vd, vq = v_hold[k]
                we = p["pp"] * wm
                i_d, i_q = x[o], x[o + 1]
                dx[o] = (vd - p["Rs"] * i_d + we * p["Ls"] * i_q) / p["Ls"]
                dx[o + 1] = (vq - p["Rs"] * i_q - we * p["Ls"] * i_d - we * p["psi"]) / p["Ls"]
                Te = 1.5 * p["pp"] * p["psi"] * i_q
                vm, sat = vmag[k], vsat[k]
            else:
                dfo, Te, vm, sat = pt.foc_motor(p, x[o:o + 4], iq_cmd, wm)
                dx[o:o + 4] = dfo
            dx[o + 4] = (Te - p["s"] / p["N"] * tauJ) / p["Jsh"]
            dx[o + 5] = wm
            tau[j] = tauJ
            if log:
                info += [iq_cmd, x[o + 1], vm, float(sat), wm, tauJ, p["s"] * thm / p["N"] - q[j]]
        m, d = (ball, db) if t < t_rel else (arm, da)
        dx[:7] = qd
        dx[7:14] = pin.aba(m, d, q, qd, tau)
        if log:
            return dx, tau, info
        return dx

    n = int(round(t_end / dt))
    every = max(1, int(round(1e-3 / dt)))
    T, Q, QD, TC, TA, INF = [], [], [], [], [], []
    rel = None
    tic = time.time()
    tcmd = tau0.copy()
    for i in range(n + 1):
        t = i * dt
        # ---- sample instants: CTC (1 kHz), then FOC (25 kHz) ----
        if dctc:
            if i % n_ctc == 0:
                qm = enc(x[:7])
                qdm = (qm - q_prev) / TS_CTC if i > 0 else np.zeros(7)
                if case.get("vel") == "sampled":
                    qdm = x[7:14].copy()
                q_prev = qm
                tau_hold = tau_next
                tau_next = ctc(t, qm, qdm)
            tcmd = tau_hold
        else:
            tcmd = ctc(t, x[:7], x[7:14])
        if dfoc and i % n_i == 0:
            v_hold[:] = v_next
            for k, j in enumerate(joints):
                p, o = P[j], 14 + 6 * k
                vd, vq, vm, sat, x[o + 2], x[o + 3] = foc_step(p, x[o + 2], x[o + 3], x[o], x[o + 1],
                                                               iq_command(p, tcmd[j]), x[o + 4], TS_I)
                v_next[k] = (vd, vq)
            vmag[:] = np.hypot(v_hold[:, 0], v_hold[:, 1])
            for k, j in enumerate(joints):
                vsat[k] = float(vmag[k] >= P[j]["Vmax"] - 1e-6)
        if i % every == 0:
            _, tau, info = f(t, x, tcmd, log=True)
            T.append(t); Q.append(x[:7].copy()); QD.append(x[7:14].copy())
            TC.append(tcmd.copy()); TA.append(tau); INF.append(info)
        if rel is None and t >= t_rel - 1e-12:
            rel = (x[:7].copy(), x[7:14].copy())
        if i == n:
            break
        if dctc:
            k1 = f(t, x, tcmd); k2 = f(t + dt / 2, x + dt / 2 * k1, tcmd)
            k3 = f(t + dt / 2, x + dt / 2 * k2, tcmd); k4 = f(t + dt, x + dt * k3, tcmd)
        else:   # continuous CTC: re-evaluated inside each stage
            g = lambda tt, xx: f(tt, xx, ctc(tt, xx[:7], xx[7:14]))
            k1 = g(t, x); k2 = g(t + dt / 2, x + dt / 2 * k1)
            k3 = g(t + dt / 2, x + dt / 2 * k2); k4 = g(t + dt, x + dt * k3)
        x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    T = np.array(T); Q = np.array(Q); QD = np.array(QD)
    TC = np.array(TC); TA = np.array(TA); INF = np.array(INF) if nj else None
    pr, vr = pt.ee_state(ball, db, ee, *rel)
    return dict(t=T, q=Q, qd=QD, tcmd=TC, tau=TA, info=INF, joints=joints, q_rel=rel[0], qd_rel=rel[1],
                p_rel=pr, v_rel=vr, runtime=time.time() - tic)


CASES = [dict(tag="ideal"),
         dict(tag="act24_jr", joints=(1, 3)),
         dict(tag="act246_jr", joints=(1, 3, 5)),
         dict(tag="dig_ctc", joints=(1, 3, 5), dig_ctc=True),
         dict(tag="dig_all", joints=(1, 3, 5), dig_ctc=True, dig_foc=True)]
EXTRA = [dict(tag="dig_ctc_noq", joints=(1, 3, 5), dig_ctc=True, bits=None),
         dict(tag="dig_ctc_16b", joints=(1, 3, 5), dig_ctc=True, bits=16),
         dict(tag="dig_ctc_20b", joints=(1, 3, 5), dig_ctc=True, bits=20),
         dict(tag="dig_ctc_vel", joints=(1, 3, 5), dig_ctc=True, vel="sampled")]


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    dt = float(args[0]) if args else 1e-5
    cases = ([CASES[0], CASES[3]] + EXTRA) if "--extra" in sys.argv else CASES
    os.makedirs(OUT, exist_ok=True)
    t, q, qd, qdd, t_rel = jd.read_input(jd.MAT)
    k = int(round(t_rel / (t[1] - t[0])))
    R, rows = {}, []
    for c in cases:
        print(f"{c['tag']} ...", flush=True)
        r = simulate(c, t, q, qd, qdd, t_rel, dt)
        R[c["tag"]] = r
        Qref = np.column_stack([np.interp(r["t"], t, q[:, j]) for j in range(7)])
        e = Qref - r["q"]
        thr = (r["t"] >= 1.5) & (r["t"] <= t_rel + 1e-9)
        er = q[k] - r["q_rel"]
        tf, L = pt.landing(r["p_rel"], r["v_rel"])
        row = dict(case=c["tag"], rel_speed_m_s=np.linalg.norm(r["v_rel"]),
                   rel_angle_deg=math.degrees(math.atan2(r["v_rel"][2], math.hypot(*r["v_rel"][:2]))),
                   land_x_m=L[0], land_y_m=L[1],
                   e2_rel_mrad=1e3 * er[1], e4_rel_mrad=1e3 * er[3], e6_rel_mrad=1e3 * er[5],
                   emax_throw_mrad=1e3 * np.abs(e[thr]).max())
        I = r["info"]
        for jj in (2, 4, 6):
            for key in ("iq_peak_A", "v_peak_V", "tauJ_peak_Nm", "tau_ripple_Nm"):
                row[f"J{jj}_{key}"] = float("nan")
            if I is not None and (jj - 1) in r["joints"]:
                b = 7 * r["joints"].index(jj - 1)
                row[f"J{jj}_iq_peak_A"] = np.abs(I[:, b]).max()
                row[f"J{jj}_v_peak_V"] = I[:, b + 2].max()
                row[f"J{jj}_tauJ_peak_Nm"] = np.abs(I[:, b + 5]).max()
                # command noise: RMS of the torque command minus its 11 ms moving average, during the throw
                tc = r["tcmd"][:, jj - 1]
                sm = np.convolve(tc, np.ones(11) / 11, mode="same")
                row[f"J{jj}_tau_ripple_Nm"] = np.sqrt(np.mean((tc - sm)[thr] ** 2))
        row["runtime_s"] = r["runtime"]
        rows.append(row)
    Li = np.array([rows[0]["land_x_m"], rows[0]["land_y_m"]]); si = rows[0]["rel_speed_m_s"]
    for rr in rows:
        L = np.array([rr["land_x_m"], rr["land_y_m"]])
        rr["dLand_vs_ideal_mm"] = 1e3 * np.linalg.norm(L - Li) * (1 if L[0] >= Li[0] else -1)
        rr["dSpeed_vs_ideal_pct"] = 100 * (rr["rel_speed_m_s"] / si - 1)
    name = "predict_digital_extra" if "--extra" in sys.argv else "predict_digital"
    pt.write_csv(os.path.join(OUT, name + ".csv"), rows)
    print("\ncase           speed m/s  angle deg  dLand(ideal) mm  e2/e4/e6 at release mrad   "
          "J6 iq peak A  J6 |v| V  J2 cmd noise RMS Nm")
    for rr in rows:
        print(f"{rr['case']:14s} {rr['rel_speed_m_s']:9.4f}  {rr['rel_angle_deg']:8.3f}  "
              f"{rr['dLand_vs_ideal_mm']:14.3f}   {rr['e2_rel_mrad']:7.3f} {rr['e4_rel_mrad']:7.3f} "
              f"{rr['e6_rel_mrad']:7.3f}   {rr['J6_iq_peak_A']:10.3f}  {rr['J6_v_peak_V']:7.2f}  "
              f"{rr['J2_tau_ripple_Nm']:8.3f}")
    if "--extra" not in sys.argv:
        figure(R, t, q, t_rel)


def figure(R, t, q, t_rel):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    col = {"ideal": "#1f77b4", "act24_jr": "#7f7f7f", "act246_jr": "#ff7f0e", "dig_ctc": "#2ca02c",
           "dig_all": "#d62728"}
    fig, ax = plt.subplots(5, 1, figsize=(10, 13))
    for tag, r in R.items():
        Qref = np.column_stack([np.interp(r["t"], t, q[:, j]) for j in range(7)])
        e = 1e3 * (Qref - r["q"])
        for a, jj in zip(ax[:3], (1, 3, 5)):
            a.plot(r["t"], e[:, jj], color=col[tag], label=tag, lw=1)
        ax[3].plot(r["t"], r["tcmd"][:, 1], color=col[tag], label=tag, lw=1)
        if r["info"] is not None and 5 in r["joints"]:
            b = 7 * r["joints"].index(5)
            ax[4].plot(r["t"], r["info"][:, b + 1], color=col[tag], label=tag, lw=1)
    for a, lab in zip(ax, ("e2 (mrad)", "e4 (mrad)", "e6 (mrad)", "joint-2 torque command (N m)",
                           "joint-6 iq (A)")):
        a.axvline(t_rel, color="k", ls=":", lw=1); a.set_xlim(1.4, 2.6); a.grid(True); a.set_ylabel(lab)
    ax[4].set_xlabel("time (s)")
    ax[0].legend(loc="best", fontsize=8)
    ax[0].set_title("Joint-6 actuator and digital control (Python prediction)")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "predict_digital.png"), dpi=120)


if __name__ == "__main__":
    main()
