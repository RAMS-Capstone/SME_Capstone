"""
Why the CTC gains cannot simply be raised: stability of CTC + elastic gear, one joint, linear model.

Two-mass model of one actuated joint (link inertia M_L, reflected rotor inertia Jr = N^2 (Jm + J_WG),
gear spring Kg, damper cg = 2 zeta sqrt(Kg Jr)), the CTC feeding back the LINK angle (non-collocated):
    M_L qL'' = Kg (qM - qL) + cg (qM' - qL')
    Jr  qM'' = tau - Kg (qM - qL) - cg (qM' - qL'),     tau = (M_L + Jr) (-Kp qL - Kd qL')
Kp = wn^2, Kd = 2 wn (critically damped design, as in the Simulink CTC with wn = 10).
The current loop (1 kHz) is taken as ideal.  Prints the wn above which the closed loop is unstable.

Digital CTC (2026-12-16, build_stage4_digital.m): the same loop sampled every Ts = 1 ms. The controller
reads qL[k], estimates the speed as (qL[k] - qL[k-1]) / Ts and its torque is held over the NEXT period
(one-sample computation delay, zero-order hold). Exact ZOH discretization of the plant, stability from
the eigenvalues of the sampled loop (|z| < 1). Encoder quantization is noise, not part of this linear test.

Joints: 2 and 4 (EC-i 52 + CSG-17-100, Jr 0.249, Kg 1.4e4), 6 (EC 32 flat + CSF-11-100, Jr 0.047, Kg 2.7e3).

Usage : python stage4_throw/gain_stability.py      Output: stage4_throw/results/gain_stability.csv
"""
import os
import numpy as np
from scipy.linalg import expm

ZETA = 0.05
TS = 1e-3
JOINTS = (("joint 4 (M44 ~0.23)", 0.23, 0.249, 1.4e4),
          ("joint 2 (M22 ~1.2-1.3)", 1.25, 0.249, 1.4e4),
          ("joint 6 (M66 ~0.01)", 0.0105, 100 ** 2 * (35e-7 + 0.012e-4), 0.27e4))


def plant(ml, jr, kg):
    cg = 2 * ZETA * np.sqrt(kg * jr)
    a = np.zeros((4, 4))
    a[0, 1] = a[2, 3] = 1
    a[1] = [-kg / ml, -cg / ml, kg / ml, cg / ml]
    a[3] = [kg / jr, cg / jr, -kg / jr, -cg / jr]
    b = np.array([0, 0, 0, 1 / jr])
    return a, b


def max_real(ml, jr, kg, wn, jr_in_ctc=True):
    """Continuous-time loop: largest real part of the closed-loop eigenvalues (> 0 unstable)."""
    kp, kd = wn ** 2, 2 * wn
    mc = ml + (jr if jr_in_ctc else 0.0)
    a, b = plant(ml, jr, kg)
    a = a - np.outer(b, [mc * kp, mc * kd, 0, 0])
    return np.linalg.eigvals(a).real.max()


def max_abs_z(ml, jr, kg, wn, jr_in_ctc=True, ts=TS):
    """Sampled loop with backward-difference speed and one-sample delay: largest |z| (> 1 unstable)."""
    kp, kd = wn ** 2, 2 * wn
    mc = ml + (jr if jr_in_ctc else 0.0)
    a, b = plant(ml, jr, kg)
    m = np.zeros((5, 5)); m[:4, :4] = a; m[:4, 4] = b
    e = expm(m * ts)
    ad, bd = e[:4, :4], e[:4, 4]
    # z = [qL, qL', qM, qM', qL(k-1), u]: u = torque applied during this period
    A = np.zeros((6, 6))
    A[:4, :4] = ad; A[:4, 5] = bd
    A[4, 0] = 1                                                   # qprev(k+1) = qL(k)
    A[5, 0] = -mc * (kp + kd / ts); A[5, 4] = mc * kd / ts        # u(k+1) = controller output at k
    return np.abs(np.linalg.eigvals(A)).max()


def main():
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results", "gain_stability.csv")
    ws = np.arange(5, 120, 0.25)
    rows = []
    for name, ml, jr, kg in JOINTS:
        for jr_on in (True, False):
            crit = next((w for w in ws if max_real(ml, jr, kg, w, jr_on) > 0), float("nan"))
            critd = next((w for w in ws if max_abs_z(ml, jr, kg, w, jr_on) > 1), float("nan"))
            rows.append((name, ml, jr, kg, int(jr_on), crit, critd, max_real(ml, jr, kg, 10.0, jr_on),
                         max_abs_z(ml, jr, kg, 10.0, jr_on)))
            print(f"{name:24s} ctc_Jr {'on ' if jr_on else 'off'}: unstable from wn = {crit:6.2f} rad/s "
                  f"(continuous), {critd:6.2f} rad/s (1 kHz + delay);  wn 10 = {100 * 10 / crit:3.0f} % / "
                  f"{100 * 10 / critd:3.0f} % of the limit")
    with open(out, "w") as fh:
        fh.write("joint,M_L_kgm2,Jr_kgm2,Kg_Nm_rad,ctc_Jr_on,wn_unstable_rad_s,wn_unstable_digital_rad_s,"
                 "max_real_eig_at_wn10,max_abs_z_digital_at_wn10\n")
        for r in rows:
            fh.write(f'"{r[0]}",{r[1]},{r[2]:.4f},{r[3]:.0f},{r[4]},{r[5]:.2f},{r[6]:.2f},{r[7]:.4f},{r[8]:.5f}\n')


if __name__ == "__main__":
    main()
