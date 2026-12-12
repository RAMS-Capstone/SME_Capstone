function export_throw_trace(joints)
% EXPORT_THROW_TRACE  1 ms throw traces of joints 2, 4, 6 from the payload-CTC ideal model.
%
%   Replaces the Python estimates data/joint<k>_throw_estimate.csv (analysis/joint_demand_throw.py,
%   Kinova URDF, a few % off MATLAB's robot) with the Simulink numbers:
%     model  Gen3_J2_ctc, ctc_Jr = 0 (ideal torque, CTC knows the ball, 3a: 0.026 mrad on the throw)
%     input  baseline_input_decel.mat (0-4 s, release 2.1 s), output every 1 ms
%   Output: ../data/joint<k>_throw_trace_1ms.csv, same columns as data/joint2_baseline_trace.csv
%           (TorqueBeforeLimit = CTC command, TorqueApplied = torque into the joint)
%   Takes about 1 minute (ideal model). Then:  python analysis/candidate_sizing_j2.py data/joint4_throw_trace_1ms.csv <outdir>
if nargin < 1, joints = [2 4 6]; end
here = fileparts(mfilename('fullpath'));
m = 'Gen3_J2_ctc';
ensure_stage3_model(m);
if ~bdIsLoaded(m), load_system(fullfile(here,[m '.slx'])); end
S = load(fullfile(here,'baseline_input_decel.mat'));
in = Simulink.SimulationInput(m);
for v = {'q_cmd','qd_cmd','qdd_cmd','t_release_plan'}, in = in.setVariable(v{1}, S.(v{1})); end
in = in.setVariable('ctc_Jr', zeros(7,1), 'Workspace', m);
in = in.setModelParameter('StopTime','4', 'OutputOption','SpecifiedOutputTimes', 'OutputTimes','0:0.001:4');
out = sim(in);
t = (0:0.001:4)';
q = rows(out.q_actual, t); qd = rows(out.qd_actual, t);
tau = rows(out.tau_applied, t); tcm = rows(out.tau_joint, t);
dd = fullfile(here,'..','data');
for J = joints
    T = table(t, tcm(:,J), tau(:,J), qd(:,J), q(:,J), tau(:,J).*qd(:,J), 'VariableNames', ...
        {'Time_s','TorqueBeforeLimit_Nm','TorqueApplied_Nm','ActualVelocity_rad_s','ActualPosition_rad','MechanicalPower_W'});
    f = fullfile(dd, sprintf('joint%d_throw_trace_1ms.csv', J));
    writetable(T, f);
    fprintf('joint %d: peak torque %.2f N m, RMS %.2f N m, peak speed %.3f rad/s -> %s\n', J, ...
        max(abs(tau(:,J))), sqrt(trapz(t, tau(:,J).^2)/4), max(abs(qd(:,J))), f);
end
end

function y = rows(ts, t)
d = ts.Data;
if ndims(d) == 3, d = reshape(permute(d,[3 1 2]), size(d,3), []); end
if size(d,2) ~= 7 && size(d,1) == 7, d = d.'; end
[tu, iu] = unique(ts.Time, 'last');
y = interp1(tu, d(iu,:), t, 'linear', 'extrap');
end
