"""
Stage 4, CTC gains: how much do the landing shifts depend on the CTC feedback gains?  (Python, no MATLAB)

The Simulink CTC uses Kp = 100, Kd = 20 (Gen3_throw_baseline): a = qdd_ref + Kp e + Kd ed, a critically
damped error loop with natural frequency wn = sqrt(Kp) = 10 rad/s (1.6 Hz).  That is soft.  Here the same
throw is run with wn = 10, 20, 40 rad/s (Kp = wn^2, Kd = 2 wn).  40 rad/s (6.4 Hz) stays well below the
gear mode (~38 Hz) and the 1 kHz current loop.

Cases per gain: ideal (reference for that gain), act24_jr, act24_nojr (CTC does not know the rotors),
fric (gear friction 2.9 Ncm + eta 0.7 on joints 2/4, no compensation, see predict_friction.py).

Usage : python stage4_throw/predict_gains.py [dt]   (repository root, ~8 min)
Output: stage4_throw/results/predict_gains.csv
"""
import math, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import predict_throw as pt
import predict_friction as pf

WN = (10.0, 20.0, 40.0)
CASES = [dict(tag="act24_jr", act=True, ctc_jr=True),
         dict(tag="act24_nojr", act=True, ctc_jr=False),
         dict(tag="act24_fric", act=True, ctc_jr=True, fric=dict(T0=pf.T0_CAT, mu=pf.mu(0.7)))]


def main():
    dt = float(sys.argv[1]) if len(sys.argv) > 1 else 1e-5
    t, q, qd, qdd, t_rel = pt.jd.read_input(pt.jd.MAT)
    k = int(round(t_rel / (t[1] - t[0])))
    rows = []
    for wn in WN:
        pt.KP, pt.KD = wn ** 2, 2 * wn
        base = pt.simulate(dict(act=False, ctc_jr=False), t, q, qd, qdd, t_rel, dt)
        _, Li = pt.landing(base["p_rel"], base["v_rel"])
        si = np.linalg.norm(base["v_rel"])
        for c in CASES:
            print(f"wn {wn:g}: {c['tag']} ...", flush=True)
            r = pt.simulate(c, t, q, qd, qdd, t_rel, dt)
            _, L = pt.landing(r["p_rel"], r["v_rel"])
            er = q[k] - r["q_rel"]
            I = r["info"]
            rows.append(dict(wn_rad_s=wn, Kp=pt.KP, Kd=pt.KD, case=c["tag"],
                             ideal_land_x_m=Li[0],
                             dLand_vs_ideal_mm=1e3 * np.linalg.norm(L[:2] - Li[:2]) * (1 if L[0] >= Li[0] else -1),
                             dSpeed_vs_ideal_pct=100 * (np.linalg.norm(r["v_rel"]) / si - 1),
                             e2_rel_mrad=1e3 * er[1], e4_rel_mrad=1e3 * er[3], e6_rel_mrad=1e3 * er[5],
                             J2_iq_peak_A=np.abs(I[:, 0]).max(), J4_iq_peak_A=np.abs(I[:, 7]).max(),
                             J4_v_peak_V=I[:, 9].max(),
                             J2_tauJ_peak_Nm=np.abs(I[:, 5]).max()))
    path = os.path.join(pt.OUT, "predict_gains.csv")
    keys = list(rows[0])
    with open(path, "w") as fh:
        fh.write(",".join(keys) + "\n")
        for r in rows:
            fh.write(",".join(r[kk] if isinstance(r[kk], str) else f"{r[kk]:.6g}" for kk in keys) + "\n")
    print("wn   case             dLand mm   e2/e4/e6 at release mrad    J2 iq A  J4 iq A  J4 |v| V")
    for r in rows:
        print(f"{r['wn_rad_s']:4g} {r['case']:16s} {r['dLand_vs_ideal_mm']:9.1f}   {r['e2_rel_mrad']:8.2f} "
              f"{r['e4_rel_mrad']:8.2f} {r['e6_rel_mrad']:8.2f}   {r['J2_iq_peak_A']:6.2f}  {r['J4_iq_peak_A']:6.2f}  "
              f"{r['J4_v_peak_V']:6.2f}")


if __name__ == "__main__":
    main()
