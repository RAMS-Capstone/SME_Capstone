"""
Stage 4, friction: how much does gear friction / efficiency move the landing point?  (Python, no MATLAB)

Same simulation as predict_throw.py (Gen3 URDF + CTC + joint-2/4 actuators, 24 V, ctc_Jr on), with a
friction torque on each actuator's motor shaft (input side of the gear, where Harmonic Drive specifies it):

    (Jm + J_WG) dwm/dt = Te - (s/N) tau_J - tf,     tf = sgn(wm) * (T0 + mu * |tau_J| / N)

  T0  no-load torque at the input.  Harmonic Drive CSG-2A catalogue (ED 1019654), Table 32.2:
      no-load starting torque, size 17, ratio 100 = 2.9 Ncm.  The running torque at 2000-3500 rpm is
      higher (only given as a graph, Illustration 31.1), so 2.9 Ncm is a lower bound.
  mu  load-dependent loss.  Driving: Te N = tau_J (1 + mu) -> efficiency 1/(1 + mu).  Back-driving:
      efficiency 1 - mu.  mu = 1/eta - 1, eta = 0.7 is the team's assumption (docs/02, 0.6-0.8 range).
  sgn smooth: tanh(wm / 1 rad/s) (motor side, = 0.01 rad/s at the joint).

Friction feed-forward (cases *_ff): the drive adds Te_ff = sgn(wm) (T0' + mu' |tau_cmd| / N) to the
current command, wm = measured motor speed (encoder).  The CTC itself is unchanged.  T0', mu' are the
drive's estimate of the friction.  Same as the MATLAB option (act.ff_T0, act.ff_mu in J2_Actuator).

Usage : python stage4_throw/predict_friction.py [dt]   (repository root, dt default 1e-5 s, ~4 min)
Output: stage4_throw/results/predict_friction.csv, predict_friction.png
"""
import math, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import predict_throw as pt

T0_CAT = 0.029                              # N*m at the motor shaft (2.9 Ncm)


def mu(eta):
    return 1.0 / eta - 1.0


CASES = [
    dict(tag="act24_jr", note="no friction (stage 4 result)"),
    dict(tag="fric_eta0.8", fric=dict(mu=mu(0.8)), note="eta 0.8, no compensation"),
    dict(tag="fric_eta0.7", fric=dict(mu=mu(0.7)), note="eta 0.7, no compensation"),
    dict(tag="fric_eta0.6", fric=dict(mu=mu(0.6)), note="eta 0.6, no compensation"),
    dict(tag="fric_T0", fric=dict(T0=T0_CAT), note="no-load 2.9 Ncm only, no compensation"),
    dict(tag="act24_fric", fric=dict(T0=T0_CAT, mu=mu(0.7)), note="2.9 Ncm + eta 0.7, no compensation"),
    dict(tag="act24_fric_ff", fric=dict(T0=T0_CAT, mu=mu(0.7)), ff=dict(T0=T0_CAT, mu=mu(0.7)),
         note="2.9 Ncm + eta 0.7, feed-forward with the exact model"),
    dict(tag="act24_fric_ff_err", fric=dict(T0=1.3 * T0_CAT, mu=mu(0.6)), ff=dict(T0=T0_CAT, mu=mu(0.7)),
         note="real friction larger (1.3x T0, eta 0.6), feed-forward assumes 2.9 Ncm + eta 0.7"),
]


def main():
    dt = float(sys.argv[1]) if len(sys.argv) > 1 else 1e-5
    t, q, qd, qdd, t_rel = pt.jd.read_input(pt.jd.MAT)
    k = int(round(t_rel / (t[1] - t[0])))
    base = pt.simulate(dict(act=False, ctc_jr=False), t, q, qd, qdd, t_rel, dt)
    _, Li = pt.landing(base["p_rel"], base["v_rel"])
    si = np.linalg.norm(base["v_rel"])
    rows, R = [], {}
    for c in CASES:
        print(f"{c['tag']} ...", flush=True)
        cc = dict(act=True, ctc_jr=True, **{kk: c[kk] for kk in ("fric", "ff") if kk in c})
        r = pt.simulate(cc, t, q, qd, qdd, t_rel, dt)
        R[c["tag"]] = r
        tf, L = pt.landing(r["p_rel"], r["v_rel"])
        v = r["v_rel"]
        er = q[k] - r["q_rel"]
        Qref = np.column_stack([np.interp(r["t"], t, q[:, j]) for j in range(7)])
        thr = (r["t"] >= 1.5) & (r["t"] <= t_rel + 1e-9)
        I = r["info"]
        rows.append(dict(
            case=c["tag"], note=c["note"],
            rel_speed_m_s=np.linalg.norm(v),
            rel_angle_deg=math.degrees(math.atan2(v[2], math.hypot(v[0], v[1]))),
            land_x_m=L[0], land_y_m=L[1],
            dLand_vs_ideal_mm=1e3 * np.linalg.norm(L[:2] - Li[:2]) * (1 if L[0] >= Li[0] else -1),
            dSpeed_vs_ideal_pct=100 * (np.linalg.norm(v) / si - 1),
            e2_rel_mrad=1e3 * er[1], e4_rel_mrad=1e3 * er[3], e6_rel_mrad=1e3 * er[5],
            emax_throw_mrad=1e3 * np.abs((Qref - r["q"])[thr]).max(),
            J2_iq_peak_A=np.abs(I[:, 0]).max(), J2_v_peak_V=I[:, 2].max(),
            J4_iq_peak_A=np.abs(I[:, 7]).max(), J4_v_peak_V=I[:, 9].max(),
            J4_vsat_ms=I[:, 10].sum() * 1e3 * (r["t"][1] - r["t"][0]),
            J2_tauJ_peak_Nm=np.abs(I[:, 5]).max(), J4_tauJ_peak_Nm=np.abs(I[:, 12]).max()))
    path = os.path.join(pt.OUT, "predict_friction.csv")
    keys = list(rows[0])
    with open(path, "w") as fh:
        fh.write(",".join(keys) + "\n")
        for r in rows:
            fh.write(",".join(f'"{r[kk]}"' if isinstance(r[kk], str) else f"{r[kk]:.6g}" for kk in keys) + "\n")
    print(f"\nideal landing x {Li[0]:.4f} m")
    print("case                    dLand mm  speed %   angle    e2/e4/e6 at release mrad    J2/J4 iq peak A  J4 |v| V")
    for r in rows:
        print(f"{r['case']:22s} {r['dLand_vs_ideal_mm']:9.1f} {r['dSpeed_vs_ideal_pct']:8.3f} {r['rel_angle_deg']:7.2f}  "
              f"{r['e2_rel_mrad']:8.2f} {r['e4_rel_mrad']:8.2f} {r['e6_rel_mrad']:8.2f}   "
              f"{r['J2_iq_peak_A']:6.2f} {r['J4_iq_peak_A']:6.2f}   {r['J4_v_peak_V']:6.2f}")
    figure(R, t, q, t_rel)


def figure(R, t, q, t_rel):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    show = ["act24_jr", "fric_eta0.7", "act24_fric", "act24_fric_ff", "act24_fric_ff_err"]
    col = dict(zip(show, ["#1f77b4", "#ff7f0e", "#d62728", "#2ca02c", "#9467bd"]))
    fig, ax = plt.subplots(4, 1, figsize=(10, 11))
    for tag in show:
        r = R[tag]
        Qref = np.column_stack([np.interp(r["t"], t, q[:, j]) for j in range(7)])
        e = 1e3 * (Qref - r["q"])
        ax[0].plot(r["t"], e[:, 1], color=col[tag], label=tag)
        ax[1].plot(r["t"], e[:, 3], color=col[tag], label=tag)
        ax[2].plot(r["t"], r["info"][:, 1], color=col[tag], label=tag)
        p, v = r["p_rel"], r["v_rel"]
        tf, _ = pt.landing(p, v)
        s = np.linspace(0, tf, 100)
        tr = p[None, :] + v[None, :] * s[:, None] + 0.5 * pt.G[None, :] * s[:, None] ** 2
        ax[3].plot(tr[:, 0], tr[:, 2], color=col[tag], label=tag)
    for a in ax[:3]:
        a.axvline(t_rel, color="k", ls=":", lw=1); a.set_xlim(0, 2.6); a.grid(True)
    ax[0].set_ylabel("e2 (mrad)"); ax[1].set_ylabel("e4 (mrad)"); ax[2].set_ylabel("joint-2 iq (A)")
    ax[2].set_xlabel("time (s)")
    ax[0].legend(fontsize=8)
    ax[0].set_title("Throw with gear friction on joints 2/4 (Python prediction)")
    ax[3].set_xlabel("x (m)"); ax[3].set_ylabel("z (m)  ball flight"); ax[3].grid(True)
    ax[3].set_xlim(-0.7, 2.1); ax[3].set_ylim(0, 1.5); ax[3].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(pt.OUT, "predict_friction.png"), dpi=120)


if __name__ == "__main__":
    main()
