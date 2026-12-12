"""
Same throw-demand numbers as joint_demand_throw.py, but from the MATLAB 1 ms traces
data/joint{2,4,6}_throw_trace_1ms.csv (stage3_robot/export_throw_trace.m: Gen3_J2_ctc, payload CTC,
ideal torque). These replace the Python inverse-dynamics estimates data/joint*_throw_estimate.csv.

Output: analysis/results/throw_joint_demand_matlab.csv      per joint x phase
        analysis/results/throw_reuse_j2_actuator_matlab.csv joint-2 actuator on each joint (eta 0.7, 0.6)
Usage : python analysis/joint_demand_from_traces.py   (from the repository root; needs numpy, scipy)
"""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from joint_demand_throw import PHASES, twrms, reuse_j2_actuator, ROOT, OUT   # noqa: E402  (needs pinocchio import)


def main():
    rows, reuse = [], []
    for j in (2, 4, 6):
        f = os.path.join(ROOT, "data", f"joint{j}_throw_trace_1ms.csv")
        d = np.genfromtxt(f, delimiter=",", names=True)
        t, tau, w = d["Time_s"], d["TorqueApplied_Nm"], d["ActualVelocity_rad_s"]
        est = np.genfromtxt(os.path.join(ROOT, "data", f"joint{j}_throw_estimate.csv"), delimiter=",", names=True)
        P = tau * w
        for name, a, b in PHASES:
            m = (t >= a - 1e-9) & (t <= b + 1e-9)
            rows.append(dict(joint=j, phase=name, tau_peak_Nm=np.abs(tau[m]).max(), tau_rms_Nm=twrms(t[m], tau[m]),
                             speed_peak_rad_s=np.abs(w[m]).max(), P_pos_peak_W=max(P[m].max(), 0.0),
                             P_neg_peak_W=min(P[m].min(), 0.0),
                             est_tau_peak_Nm=np.abs(est["TorqueApplied_Nm"][m]).max(),
                             est_tau_rms_Nm=twrms(est["Time_s"][m], est["TorqueApplied_Nm"][m])))
        alpha = np.gradient(w, t)
        for eta in (0.7, 0.6):
            r = reuse_j2_actuator(t, tau, w, alpha, eta)
            r.update(joint=j, eta=eta, tau_hold_end_Nm=tau[-1], t_tau_peak_s=t[np.argmax(np.abs(tau))])
            reuse.append(r)
    for fname, data, first in (("throw_joint_demand_matlab.csv", rows, ["joint", "phase"]),
                               ("throw_reuse_j2_actuator_matlab.csv", reuse, ["joint", "eta"])):
        keys = first + [k for k in data[0] if k not in first]
        with open(os.path.join(OUT, fname), "w") as fh:
            fh.write(",".join(keys) + "\n")
            for r in data:
                fh.write(",".join(r[k] if isinstance(r[k], str) else f"{r[k]:.6g}" for k in keys) + "\n")
    for r in rows:
        if r["phase"] in ("throw", "decel", "all"):
            print(f"J{r['joint']} {r['phase']:5s} peak {r['tau_peak_Nm']:6.2f} (est {r['est_tau_peak_Nm']:6.2f})  "
                  f"rms {r['tau_rms_Nm']:6.2f} (est {r['est_tau_rms_Nm']:6.2f})  speed {r['speed_peak_rad_s']:.3f}  "
                  f"P {r['P_pos_peak_W']:.1f}/{r['P_neg_peak_W']:.1f}")
    for r in reuse:
        print(f"J{r['joint']} eta {r['eta']}: iq {r['iq_peak_A']:.2f}/{r['iq_rms_A']:.2f} A, |v| {r['v_peak_V']:.2f} V "
              f"@{r['v_peak_t_s']:.3f}, {r['motor_rpm_peak']:.0f} rpm, Tinert {r['Tinert_joint_peak_Nm']:.2f}, "
              f"hold {r['tau_hold_end_Nm']:.3f}, tpk {r['t_tau_peak_s']:.3f}")


if __name__ == "__main__":
    main()
