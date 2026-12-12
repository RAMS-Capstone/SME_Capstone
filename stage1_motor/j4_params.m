function p = j4_params()
% J4_PARAMS  Joint-4 actuator parameters (stage 3, second joint).
%   Decision 2026-12-12 (docs/05): joint 4 uses the SAME actuator as joint 2
%     motor maxon EC-i 52 180 W 24 V #574741, gear Harmonic Drive CSG-17-100, drive EPOS4 class, 24 V.
%   Reasons: Gen3 joints 1-4 share one "large" actuator type (Kinova spec, 39 N m, 1.3963 rad/s),
%   and the throw demand of joint 4 (MATLAB 1 ms trace, analysis/joint_demand_from_traces.py) fits it:
%     torque  peak 10.1 / RMS 4.6 N m   vs joint 2 29.8 / 15.6 N m   -> about 1/3, current is not the limit
%     speed   peak 3.23 rad/s           vs joint 2 2.69 rad/s        -> 3088 rpm motor, |v| 9.47 V of 12.47 V
%   Consequences recorded in docs/05: at 18 V (|v| limit 9.35 V) joint 4 reaches the voltage limit,
%   and the reflected inertia Jr = 0.249 kg m^2 is about equal to M44 (0.21-0.25 kg m^2), so the CTC
%   must know the joint-4 rotor (ctc_Jr(4)).
%   Change joint-4 values HERE (e.g. a smaller motor later); joint 2 stays in j2_params.
p = j2_params();
end
