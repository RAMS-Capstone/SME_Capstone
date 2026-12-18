"""
Switching inverter vs average-value inverter, joint-2 motor (maxon EC-i 52 24 V), Python.

Same digital FOC in both (25 kHz, current sampled at the PWM period start, voltage applied
the next period = 1-sample delay, as in stage4 digital models). Only the inverter differs:
  avg   : the motor sees the commanded voltage for the whole period (average-value model)
  sw    : 3 half-bridges (ideal MOSFET switches), centre-aligned triangle carrier,
          min-max (SVPWM-equivalent) injection, wye motor  v_xn = Vdc*(S_x - mean(S))
  sw_dt : + dead time (both switches off; leg voltage set by current sign through the diodes)
  sw_dt_r: + MOSFET on-resistance on every leg
Motor = three-phase (abc) equations, same as stage1_motor/verification/verify_stage1.py.
Speed is imposed (stage-1 test style) so the inverter effect on current/torque is isolated.
Usage: python predict_switching.py [out_dir]
"""
import math, sys, csv
import numpy as np

out = sys.argv[1] if len(sys.argv) > 1 else "."
kM_B = 0.0481
pp, Rs, L = 8, 0.0935 / 2, 0.123e-3 / 2
Kt = math.pi / (2 * math.sqrt(3)) * kM_B
psi = Kt / (1.5 * pp)
Vdc = 24.0
Vmax = 0.9 * Vdc / math.sqrt(3)
Imax = 20.9
wc = 2 * math.pi * 1000
Kp, Ki = wc * L, wc * Rs
Kaw = Ki / Kp
Jm, JWG, N = 170e-7, 0.079e-4, 100
Ts = 40e-6              # [A] 25 kHz PWM / current loop (j2_params p.Ts_i)
A120 = 2 * math.pi / 3
PH = (0.0, A120, -A120)

def run(mode, wm, iq_cmd, T=8e-3, dt=0.01e-6, t_dead=0.0, Rds=0.0, tsw=0.0):
    n_per = int(round(Ts / dt))
    nper = int(round(T / Ts))
    ia = ib = 0.0
    th = 0.0
    xd = xq = 0.0
    vabc_cmd = [0.0, 0.0, 0.0]   # applied this period (computed last period)
    duty = [0.5, 0.5, 0.5]
    rec_t, rec_iq, rec_te, rec_p, rec_ploss = [], [], [], [], []
    we = pp * wm
    for k in range(nper):
        # ---- sample currents, run controller (output used NEXT period) ----
        ic = -ia - ib
        d = 2 / 3 * sum(i * math.cos(th - ph) for i, ph in zip((ia, ib, ic), PH))
        q = -2 / 3 * sum(i * math.sin(th - ph) for i, ph in zip((ia, ib, ic), PH))
        iq_ref = max(-Imax, min(Imax, iq_cmd))
        ed, eq = -d, iq_ref - q
        vd_raw = Kp * ed + xd - we * L * q
        vq_raw = Kp * eq + xq + we * (L * d + psi)
        vd = max(-Vmax, min(Vmax, vd_raw))
        vql = math.sqrt(max(Vmax ** 2 - vd ** 2, 0))
        vq = max(-vql, min(vql, vq_raw))
        xd += Ts * (Ki * ed + Kaw * (vd - vd_raw))
        xq += Ts * (Ki * eq + Kaw * (vq - vq_raw))
        th_app = th + 1.5 * we * Ts           # angle advance to mid of next period (both modes)
        new_cmd = [vd * math.cos(th_app - ph) - vq * math.sin(th_app - ph) for ph in PH]
        new_duty = None
        vmx, vmn = max(new_cmd), min(new_cmd)
        off = (vmx + vmn) / 2
        new_duty = [min(1, max(0, 0.5 + (v - off) / Vdc)) for v in new_cmd]
        # ---- integrate one period with the PREVIOUS command ----
        for j in range(n_per):
            tau = (j + 0.5) / n_per          # position in period 0..1
            carrier = 1 - 2 * abs(tau - 0.5) # triangle 0 ->1 ->0 ... use valley at start
            carrier = 2 * abs(tau - 0.5)     # 1 at edges, 0 in middle (centre-aligned ON)
            ic = -ia - ib
            iabc = (ia, ib, ic)
            if mode == "avg":
                vn = vabc_cmd
                ploss = 0.0
                if t_dead > 0:   # average dead-time model: leg loses sign(i)*Vdc*t_dead/Ts
                    vleg = [v - (1 if i > 0 else -1) * Vdc * t_dead / Ts for v, i in zip(vabc_cmd, iabc)]
                    mm = sum(vleg) / 3
                    vn = [v - mm for v in vleg]
            else:
                S = []
                for x in range(3):
                    on = duty[x] > carrier
                    if t_dead > 0:
                        # leg is in dead time if within t_dead after any edge of this leg's switching
                        edge_tau = [0.5 - duty[x] / 2, 0.5 + duty[x] / 2]
                        in_dt = any(0 <= (tau - e) * Ts < t_dead for e in edge_tau)
                        if in_dt:
                            on = iabc[x] < 0      # diode: i>0 -> lower diode (0), i<0 -> upper (Vdc)
                    S.append(1.0 if on else 0.0)
                vleg = [Vdc * s - Rds * i for s, i in zip(S, iabc)]
                m = sum(vleg) / 3
                vn = [v - m for v in vleg]
                ploss = Rds * sum(i * i for i in iabc)
            e = [-we * psi * math.sin(th - ph) for ph in PH]
            dia = (vn[0] - Rs * ia - e[0]) / L
            dib = (vn[1] - Rs * ib - e[1]) / L
            ia += dt * dia
            ib += dt * dib
            th += we * dt
            if j % REC == 0:
                ic = -ia - ib
                qq = -2 / 3 * sum(i * math.sin(th - ph) for i, ph in zip((ia, ib, ic), PH))
                rec_t.append(k * Ts + j * dt)
                rec_iq.append(qq)
                rec_te.append(1.5 * pp * psi * qq)
                rec_p.append(sum(v * i for v, i in zip(vn, (ia, ib, -ia - ib))))
                # switching loss estimate: 2 transitions/leg/period, 0.5*Vdc*|i|*tsw each
                psw = sum(2 * 0.5 * Vdc * abs(i) * tsw / Ts for i in (ia, ib, -ia - ib)) if mode != "avg" else 0
                rec_ploss.append(ploss + psw)
        vabc_cmd = new_cmd
        duty = new_duty
    t = np.array(rec_t); iq = np.array(rec_iq); te = np.array(rec_te)
    sel = t > T / 2                         # steady state, last half
    return dict(t=t, iq=iq, te=te, sel=sel,
                iq_mean=iq[sel].mean(), iq_pp=np.ptp(iq[sel]),
                te_mean=te[sel].mean(), te_pp=np.ptp(te[sel]), te_rms_ripple=(te[sel] - te[sel].mean()).std(),
                p_in=np.array(rec_p)[sel].mean(), p_loss=np.array(rec_ploss)[sel].mean())

REC = 20             # record every 0.2 us (same as MATLAB: 50 ns step, Decimation 4)
T_RUN = 24e-3          # long enough for the 1 kHz PI to settle the dead-time offset; last half averaged
traces = {}
rows = []
# J2 throw peak: iq 7.14 A, motor speed peak ~ 2.69 rad/s * 100 = 269 rad/s
for wm in (0.0, 269.0):
    for iq_cmd in (3.0, 7.14):
        base = None
        for mode, kw in (("avg", {}), ("avg_dt", dict(t_dead=0.5e-6)), ("sw", {}), ("sw_dt", dict(t_dead=0.5e-6)),
                         ("sw_dt_r", dict(t_dead=0.5e-6, Rds=10e-3, tsw=50e-9))):
            r = run("avg" if mode.startswith("avg") else "sw", wm, iq_cmd, T=T_RUN, **kw)
            traces[(mode, wm, iq_cmd)] = r
            if base is None: base = r
            Pm = r["te_mean"] * wm
            rows.append(dict(inverter=mode, wm_rad_s=wm, iq_cmd_A=iq_cmd,
                             iq_mean_A=round(r["iq_mean"], 4), iq_ripple_pp_A=round(r["iq_pp"], 3),
                             Te_mean_Nm=round(r["te_mean"], 5), Te_ripple_pp_Nm=round(r["te_pp"], 4),
                             Te_mean_diff_pct=round(100 * (r["te_mean"] / base["te_mean"] - 1), 3),
                             P_inv_loss_W=round(r["p_loss"], 3), P_mech_W=round(Pm, 2)))
            print(rows[-1], flush=True)
rows = [{k: (float(v) if isinstance(v, np.floating) else v) for k, v in r.items()} for r in rows]
with open(f"{out}/predict_switching.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
for mode, c in (("sw_dt", "tab:orange"), ("avg_dt", "tab:blue"), ("avg", "k")):
    r = traces[(mode, 269.0, 7.14)]
    w = (r["t"] > 20e-3) & (r["t"] < 20.4e-3)
    ax[0].plot(1e3 * r["t"][w], r["iq"][w], color=c, lw=1.6 if mode == "avg" else 1, ls="--" if mode == "avg" else "-", label=mode)
    ax[1].plot(1e3 * r["t"][w], r["te"][w], color=c, lw=1.6 if mode == "avg" else 1, ls="--" if mode == "avg" else "-", label=mode)
ax[0].set_ylabel("iq (A)"); ax[1].set_ylabel("Te (N m)"); ax[1].set_xlabel("time (ms)")
ax[0].set_title("J2 motor, iq_cmd 7.14 A, 269 rad/s, 25 kHz: switching (dead time 0.5 us) vs average-value")
for a in ax: a.grid(alpha=.3); a.legend(loc="upper right", fontsize=8)
fig.tight_layout(); fig.savefig(f"{out}/predict_switching.png", dpi=130)
