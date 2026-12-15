function info = gen_trace_1ms
% GEN_TRACE_1MS  Re-create the 1 ms joint-2 throw trace on this PC (E4-1, 2026-12-02 request).
%   Original by 희수 (2026-12-02), produced data/joint2_baseline_trace_1ms.csv. Added to the repository
%   2026-12-15 with only the file locations changed: the repository root is found from this file
%   (was D:/...), and the outputs go to data/*_rerun.csv and data/trace_1ms_check.csv so a re-run
%   never overwrites the committed trace. Compare the rerun with data/joint2_baseline_trace_1ms.csv.
%   Model : models/original/Gen3_throw_baseline.slx (not modified, not saved)
%   Input : stage3_robot/baseline_input_decel.mat (q_cmd, qd_cmd, qdd_cmd, t_release_plan)
%   Run 1 : model settings as saved (default output, should give the 89-sample trace)
%   Run 2 : same, only output times changed: OutputOption = SpecifiedOutputTimes, 0:0.001:4
%           (solver, tolerances, MaxStep untouched, as docs/01 describes for the dense run)
%   Columns as data/joint2_baseline_trace.csv:
%     Time_s, TorqueBeforeLimit_Nm, TorqueApplied_Nm, ActualVelocity_rad_s, ActualPosition_rad, MechanicalPower_W
%   Torque = tau_joint(:,2) for both torque columns (see note in e4_log.md), Power = tau * qd.
repo = fileparts(fileparts(mfilename('fullpath')));      % this file is in <repo>/data
src = fullfile(repo,'models','original','Gen3_throw_baseline.slx');
inp = fullfile(repo,'stage3_robot','baseline_input_decel.mat');
m = 'Gen3_throw_baseline'; if bdIsLoaded(m), close_system(m,0); end
load_system(src);
S = load(inp); fn = fieldnames(S);
base = Simulink.SimulationInput(m);
for k = 1:numel(fn), base = base.setVariable(fn{k}, S.(fn{k})); end

o1 = sim(base);
in2 = base.setModelParameter('OutputOption','SpecifiedOutputTimes','OutputTimes','0:0.001:4');
o2 = sim(in2);
close_system(m,0);

T1 = j2table(o1); T2 = j2table(o2);
writetable(T1,fullfile(repo,'data','joint2_trace_default_rerun.csv'));
writetable(T2,fullfile(repo,'data','joint2_baseline_trace_1ms_rerun.csv'));

% (a0) default rerun vs committed 89-sample CSV (same settings -> environment check)
C = readtable(fullfile(repo,'data','joint2_baseline_trace.csv'));
info.default_rows = height(T1); info.committed_rows = height(C);
info.default_same_time_grid = height(T1) == height(C) && max(abs(T1.Time_s - C.Time_s)) < 1e-12;
if info.default_same_time_grid
    info.default_vs_committed_maxdiff_tau  = max(abs(T1.TorqueApplied_Nm - C.TorqueApplied_Nm));
    info.default_vs_committed_maxdiff_vel  = max(abs(T1.ActualVelocity_rad_s - C.ActualVelocity_rad_s));
    info.default_vs_committed_maxdiff_pos  = max(abs(T1.ActualPosition_rad - C.ActualPosition_rad));
    info.default_vs_committed_maxdiff_pow  = max(abs(T1.MechanicalPower_W - C.MechanicalPower_W));
end
% (a) 1 ms trace interpolated at the 89 committed sample times
[tu, iu] = unique(T2.Time_s);                       % drop exact duplicate times for interp1
I = @(col) interp1(tu, T2.(col)(iu), C.Time_s, 'linear');
info.dense_rows = height(T2); info.dense_dt_max = max(diff(T2.Time_s));
info.dense_n_duplicate_times = height(T2) - numel(tu);
info.dense_vs_committed_maxdiff_tau = max(abs(I('TorqueApplied_Nm') - C.TorqueApplied_Nm));
info.dense_vs_committed_maxdiff_vel = max(abs(I('ActualVelocity_rad_s') - C.ActualVelocity_rad_s));
info.dense_vs_committed_maxdiff_pos = max(abs(I('ActualPosition_rad') - C.ActualPosition_rad));
info.dense_vs_committed_maxdiff_pow = max(abs(I('MechanicalPower_W') - C.MechanicalPower_W));
% (b) docs/03 section 4 / docs/01 numbers
info.dense_tau_peak_Nm = max(abs(T2.TorqueApplied_Nm));
info.dense_vel_peak_rad_s = max(abs(T2.ActualVelocity_rad_s));
info.dense_motor_rpm_peak = info.dense_vel_peak_rad_s*100*60/(2*pi);
info.dense_power_peak_W = max(T2.MechanicalPower_W);
info.dense_power_min_W = min(T2.MechanicalPower_W);
info.dense_tau_rms_Nm = sqrt(trapz(tu, T2.TorqueApplied_Nm(iu).^2)/(tu(end)-tu(1)));
info.default_tau_peak_Nm = max(abs(T1.TorqueApplied_Nm));
info.all_joints_tau_peak_Nm = max(abs(squeeze2(o2.tau_joint.Data)), [], 'all');
disp(info); writetable(struct2table(info),fullfile(repo,'data','trace_1ms_check.csv'));
end

function T = j2table(o)
t = o.tau_joint.Time; tau = squeeze2(o.tau_joint.Data);
q = squeeze2(o.q_actual.Data); qd = squeeze2(o.qd_actual.Data);
assert(isequal(o.q_actual.Time, t) && isequal(o.qd_actual.Time, t), 'time grids differ');
T = table(t, tau(:,2), tau(:,2), qd(:,2), q(:,2), tau(:,2).*qd(:,2), 'VariableNames', ...
  {'Time_s','TorqueBeforeLimit_Nm','TorqueApplied_Nm','ActualVelocity_rad_s','ActualPosition_rad','MechanicalPower_W'});
end

function d = squeeze2(d)
if ndims(d) == 3, d = permute(d, [3 1 2]); d = reshape(d, size(d,1), []); end
if size(d,2) ~= 7 && size(d,1) == 7, d = d.'; end
end
