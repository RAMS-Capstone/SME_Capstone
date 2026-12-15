"""
Why the CTC gains cannot simply be raised: stability of CTC + elastic gear, one joint, linear model.

Two-mass model of one actuated joint (link inertia M_L, reflected rotor inertia Jr = N^2 (Jm + J_WG),
gear spring Kg, damper cg = 2 zeta sqrt(Kg Jr)), the CTC feeding back the LINK angle (non-collocated):
    M_L qL'' = Kg (qM - qL) + cg (qM' - qL')
    Jr  qM'' = tau - Kg (qM - qL) - cg (qM' - qL'),     tau = (M_L + Jr) (-Kp qL - Kd qL')
Kp = wn^2, Kd = 2 wn (critically damped design, as in the Simulink CTC with wn = 10).
The current loop (1 kHz) is taken as ideal.  Prints the wn above which the closed loop is unstable.

Usage : python stage4_throw/gain_stability.py      Output: stage4_throw/results/gain_stability.csv
"""
import os
import numpy as np

KG, JR, ZETA = 1.4e4, 0.249, 0.05
CG = 2 * ZETA * np.sqrt(KG * JR)


def max_real(ml, wn, jr_in_ctc=True):
    kp, kd = wn ** 2, 2 * wn
    mc = ml + (JR if jr_in_ctc else 0.0)
    a = np.zeros((4, 4))
    a[0, 1] = a[2, 3] = 1
    a[1] = [-KG / ml, -CG / ml, KG / ml, CG / ml]
    a[3] = [(KG - mc * kp) / JR, (CG - mc * kd) / JR, -KG / JR, -CG / JR]
    return np.linalg.eigvals(a).real.max()


def main():
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results", "gain_stability.csv")
    ws = np.arange(5, 60, 0.25)
    rows = []
    for name, ml in (("joint 4 (M44 ~0.23)", 0.23), ("joint 2 (M22 ~1.2-1.3)", 1.25)):
        for jr_on in (True, False):
            crit = next((w for w in ws if max_real(ml, w, jr_on) > 0), float("nan"))
            rows.append((name, ml, int(jr_on), crit, max_real(ml, 10.0, jr_on)))
            print(f"{name:24s} ctc_Jr {'on ' if jr_on else 'off'}: unstable from wn = {crit:5.2f} rad/s, "
                  f"slowest decay at wn 10: {-max_real(ml, 10.0, jr_on):.2f} 1/s")
    with open(out, "w") as fh:
        fh.write("joint,M_L_kgm2,ctc_Jr_on,wn_unstable_rad_s,max_real_eig_at_wn10\n")
        for r in rows:
            fh.write(f'"{r[0]}",{r[1]},{r[2]},{r[3]:.2f},{r[4]:.4f}\n')


if __name__ == "__main__":
    main()
