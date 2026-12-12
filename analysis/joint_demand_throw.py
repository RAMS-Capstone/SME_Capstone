"""
Per-joint actuator demand of the baseline throw, for ALL joints (stage 3: which joint next, and how big).

Why this script: data/ only has joint 2 (joint2_baseline_trace*.csv). Joints 4 and 6 need the same
numbers before an actuator is chosen for them. Instead of waiting for a MATLAB run, the joint torques
are computed here from the commanded trajectory with inverse dynamics:

    tau(t) = M(q) qdd + C(q, qd) qd + g(q)      at q = q_cmd, qd = qd_cmd, qdd = qdd_cmd
    robot  = Kinova Gen3 URDF (analysis/gen3_kortex_novision.urdf) + 0.1 kg ball at the end
             effector while t < t_release_plan (2.1 s), without the ball afterwards.

This is what the payload CTC (Gen3_J2_payload / Gen3_J2_ctc) commands when tracking is perfect
(stage 3, item 3a: max error 0.026 mrad on the throw), so it is the joint torque an actuator must give.

LIMITS (read before using the numbers)
  - The URDF is Kinova's ros_kortex file, not MATLAB's loadrobot('kinovaGen3') used in the Simulink
    model. They differ by a few %: this script checks joint 2 against the MATLAB 1 ms trace and
    prints the difference (2026-12-12: peak 31.6 vs 29.75 N m, hold -9.83 vs -9.27 N m, ~6 % high).
    The exact MATLAB numbers come from stage3_robot/export_throw_trace.m (run on a PC with MATLAB).
  - Rotor inertia is not included (it is added by the sizing step, motor side).

Input : stage3_robot/baseline_input_decel.mat (timeseries q_cmd, qd_cmd, qdd_cmd 7x1x4001, read
        from the MAT file's object section without MATLAB), data/joint2_baseline_trace_1ms.csv
Output: data/joint<k>_throw_estimate.csv  (k = 2, 4, 6; same columns as joint2_baseline_trace.csv)
        analysis/results/throw_joint_demand.csv   per joint x phase: peak/RMS torque, speed, power
        analysis/results/throw_reuse_j2_actuator.csv  joint 2 actuator (EC-i 52 24 V + CSG-17-100)
                                                       driving each joint: iq, |v|, motor speed
Needs : numpy, scipy, pinocchio (pip install pin)
Usage : python analysis/joint_demand_throw.py          (from the repository root)
"""
import io, math, os, struct, sys
import numpy as np
import scipy.io as sio

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MAT = os.path.join(ROOT, "stage3_robot", "baseline_input_decel.mat")
URDF = os.path.join(ROOT, "analysis", "gen3_kortex_novision.urdf")
J2CSV = os.path.join(ROOT, "data", "joint2_baseline_trace_1ms.csv")
OUT = os.path.join(ROOT, "analysis", "results")
BALL = 0.1                 # kg, point mass at the end-effector origin (same as the Simulink plant)
PHASES = [("prep", 0.0, 1.5), ("throw", 1.5, 2.1), ("decel", 2.1, 2.6), ("hold", 2.6, 4.0),
          ("all", 0.0, 4.0)]


def read_input(path):
    """q_cmd, qd_cmd, qdd_cmd from the MAT file without MATLAB.
    The three timeseries are MATLAB objects; their numbers sit in __function_workspace__ as plain
    double arrays: a time vector (4001) followed by the data (7*4001, stored 7x1x4001 -> row = sample).
    The order in the file is q_cmd, qd_cmd, qdd_cmd; it is checked by differentiation below."""
    d = sio.loadmat(path)
    blob = d["__function_workspace__"].tobytes()
    arrs = []
    for i in range(0, len(blob) - 8, 4):
        typ, nb = struct.unpack("<II", blob[i:i + 8])
        if typ == 9 and nb >= 8000 and nb % 8 == 0 and i + 8 + nb <= len(blob):   # miDOUBLE
            arrs.append(np.frombuffer(blob[i + 8:i + 8 + nb], "<f8"))
    times = [a for a in arrs if a.size == 4001]
    data = [a.reshape(-1, 7) for a in arrs if a.size == 7 * 4001]
    assert len(times) == 3 and len(data) == 3, "unexpected MAT layout"
    t = times[0]
    assert all(np.array_equal(t, x) for x in times) and abs(t[1] - 0.001) < 1e-12
    q, qd, qdd = data
    # order check: qd ~ dq/dt, qdd ~ dqd/dt
    assert np.abs(np.gradient(q, t, axis=0) - qd).max() < 1e-3
    assert np.abs(np.gradient(qd, t, axis=0) - qdd).max() < 0.1
    t_rel = float(np.squeeze(d["t_release_plan"]))
    return t, q, qd, qdd, t_rel


def models():
    import pinocchio as pin          # only needed here (joint_demand_from_traces.py imports this file without it)
    arm = pin.buildModelFromUrdf(URDF)
    ball = pin.buildModelFromUrdf(URDF)
    ee = ball.getFrameId("end_effector_link")
    f = ball.frames[ee]
    ball.inertias[f.parentJoint] += pin.Inertia(BALL, f.placement.translation, np.zeros((3, 3)))
    return arm, ball


def inverse_dynamics(t, q, qd, qdd, t_rel):
    import pinocchio as pin
    arm, ball = models()
    da, db = arm.createData(), ball.createData()
    tau = np.zeros_like(q); Mdiag = np.zeros_like(q)
    for k in range(len(t)):
        m, d = (ball, db) if t[k] < t_rel else (arm, da)
        tau[k] = pin.rnea(m, d, q[k], qd[k], qdd[k])
        Mdiag[k] = np.diag(pin.crba(m, d, q[k]))
    return tau, Mdiag


def twrms(t, x):
    return math.sqrt(np.trapezoid(x ** 2, t) / (t[-1] - t[0]))


def reuse_j2_actuator(t, tau, w, alpha, eta=0.7):
    """Joint-2 actuator (docs/03 table 5) driving this joint: same formulas as candidate_sizing_j2.py
    (eta_f = eta_b = eta, 25 C, rotor + wave generator inertia, id = 0)."""
    N, Kt, pp = 100, math.pi / (2 * math.sqrt(3)) * 0.0481, 8
    psi, Rs, Ls = Kt / (1.5 * pp), 0.0935 / 2, 0.123e-3 / 2
    Jm = 170e-7 + 0.079e-4
    P = tau * w
    Tload = np.where(P < -1e-3, tau * eta / N, tau / (N * eta))
    Tm = Tload + Jm * N * alpha
    iq = Tm / Kt
    we = pp * N * w
    vq = Rs * iq + Ls * np.gradient(iq, t) + we * psi
    vd = -we * Ls * iq
    v = np.hypot(vd, vq)
    return dict(iq_peak_A=np.abs(iq).max(), iq_rms_A=twrms(t, iq), v_peak_V=v.max(),
                v_peak_t_s=t[np.argmax(v)], motor_rpm_peak=np.abs(N * w).max() * 60 / (2 * math.pi),
                Tm_peak_Nm=np.abs(Tm).max(), Tm_rms_Nm=twrms(t, Tm),
                Tinert_joint_peak_Nm=np.abs(Jm * N * alpha).max() * N,
                Jr_kgm2=N ** 2 * Jm)


def main():
    os.makedirs(OUT, exist_ok=True)
    t, q, qd, qdd, t_rel = read_input(MAT)
    tau, Mdiag = inverse_dynamics(t, q, qd, qdd, t_rel)
    moving = [j for j in range(7) if np.abs(qd[:, j]).max() > 1e-6]
    print("moving joints:", [j + 1 for j in moving], " t_release_plan =", t_rel)

    # ---- check against the MATLAB joint-2 trace (CTC output of the old baseline) ----
    ref = np.genfromtxt(J2CSV, delimiter=",", names=True)
    r2 = ref["TorqueApplied_Nm"]
    chk = dict(peak_this=np.abs(tau[:, 1]).max(), peak_matlab=np.abs(r2).max(),
               rms_this=twrms(t, tau[:, 1]), rms_matlab=twrms(ref["Time_s"], r2),
               hold_this=tau[-1, 1], hold_matlab=r2[-1],
               max_abs_diff=np.abs(tau[:, 1] - r2).max())
    print("joint 2 check vs MATLAB 1 ms trace: " + ", ".join(f"{k} {v:.3f}" for k, v in chk.items()))
    scale = chk["rms_matlab"] / chk["rms_this"]

    rows = []
    for j in range(7):
        P = tau[:, j] * qd[:, j]
        for name, a, b in PHASES:
            m = (t >= a - 1e-9) & (t <= b + 1e-9)
            rows.append(dict(joint=j + 1, phase=name, t0=a, t1=b,
                             tau_peak_Nm=np.abs(tau[m, j]).max(), tau_rms_Nm=twrms(t[m], tau[m, j]),
                             speed_peak_rad_s=np.abs(qd[m, j]).max(), acc_peak_rad_s2=np.abs(qdd[m, j]).max(),
                             P_pos_peak_W=max(P[m].max(), 0.0), P_neg_peak_W=min(P[m].min(), 0.0),
                             M_jj_min=Mdiag[m, j].min(), M_jj_max=Mdiag[m, j].max()))
    keys = list(rows[0])
    with open(os.path.join(OUT, "throw_joint_demand.csv"), "w") as f:
        f.write(",".join(keys) + "\n")
        for r in rows:
            f.write(",".join(r[k] if isinstance(r[k], str) else f"{r[k]:.6g}" for k in keys) + "\n")

    reuse = []
    for j in (1, 3, 5):
        alpha = np.gradient(qd[:, j], t)
        for eta in (0.7, 0.6):
            r = reuse_j2_actuator(t, tau[:, j], qd[:, j], alpha, eta)
            r.update(joint=j + 1, eta=eta, tau_peak_Nm=np.abs(tau[:, j]).max(),
                     tau_rms_Nm=twrms(t, tau[:, j]), speed_peak_rad_s=np.abs(qd[:, j]).max(),
                     Jr_over_Mjj_min=r["Jr_kgm2"] / Mdiag[:, j].max(),
                     Jr_over_Mjj_max=r["Jr_kgm2"] / Mdiag[:, j].min())
            reuse.append(r)
    keys = ["joint", "eta"] + [k for k in reuse[0] if k not in ("joint", "eta")]
    with open(os.path.join(OUT, "throw_reuse_j2_actuator.csv"), "w") as f:
        f.write(",".join(keys) + "\n")
        for r in reuse:
            f.write(",".join(f"{r[k]:.6g}" for k in keys) + "\n")

    for j in (1, 3, 5):
        P = tau[:, j] * qd[:, j]
        arr = np.column_stack([t, tau[:, j], tau[:, j], qd[:, j], q[:, j], P])
        np.savetxt(os.path.join(ROOT, "data", f"joint{j + 1}_throw_estimate.csv"), arr, delimiter=",",
                   header="Time_s,TorqueBeforeLimit_Nm,TorqueApplied_Nm,ActualVelocity_rad_s,"
                          "ActualPosition_rad,MechanicalPower_W", comments="", fmt="%.9g")

    print(f"\nRMS scale MATLAB/this on joint 2: {scale:.3f} (apply to joints 4, 6 for a rough MATLAB-equivalent)")
    print("\njoint  phase  tau_peak  tau_rms  speed_peak  M_jj range")
    for r in rows:
        if r["joint"] in (2, 4, 6) and r["phase"] in ("throw", "decel", "all"):
            print(f"{r['joint']:5d}  {r['phase']:5s}  {r['tau_peak_Nm']:8.2f}  {r['tau_rms_Nm']:7.2f}  "
                  f"{r['speed_peak_rad_s']:10.3f}  {r['M_jj_min']:.3f}-{r['M_jj_max']:.3f}")
    print("\njoint-2 actuator reused on joints 2/4/6:")
    for r in reuse:
        print(f"  J{r['joint']} eta {r['eta']}: iq peak {r['iq_peak_A']:.1f} A rms {r['iq_rms_A']:.1f} A, "
              f"|v| peak {r['v_peak_V']:.2f} V at {r['v_peak_t_s']:.3f} s, motor {r['motor_rpm_peak']:.0f} rpm, "
              f"Jr/M_jj {r['Jr_over_Mjj_min']:.2f}-{r['Jr_over_Mjj_max']:.2f}")


if __name__ == "__main__":
    main()
