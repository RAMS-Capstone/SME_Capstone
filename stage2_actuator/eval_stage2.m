function eval_stage2
% EVAL_STAGE2  Stage-2 evaluation, measurement only (no pass/fail; 2026-12-08 희수, Claude Code).
% Uses J2_Actuator.slx / J2_Actuator_TestBench.slx built by this folder's build scripts, unmodified;
% parameters are changed only by overriding the model-workspace struct 'act' per run.
%   S2-E1  gear damping ratio zeta = 0.02 / 0.05 (model) / 0.1 / 0.2 on the bench, joint held:
%          10 N m step (T1) and 100 N m step (T3, current-limited)
%   S2-E3  throw torque into J2_Actuator with the joint motion imposed from the 1 ms trace:
%          tau_cmd = joint torque of the ideal-torque throw; q_J, qd_J = trace
%          cases: no feed-forward / + Jr*qdd feed-forward (what ctc_Jr does), zeta 0.05,
%          and with feed-forward at zeta 0.02 and 0.2
% Input:  ../data/joint2_baseline_trace_1ms.csv (1 ms ideal-torque throw trace)
% Output: results/stage2_eval_damping.csv/.png, results/stage2_eval_throw.csv/.png
here = fileparts(mfilename('fullpath'));
out = fullfile(here,'results');
find_stage1(here);                                               % j2_params, overcurrent_report on path
tb = 'J2_Actuator_TestBench'; am = 'J2_Actuator';
assert(isfile(fullfile(here,[tb '.slx'])) && isfile(fullfile(here,[am '.slx'])), 'Run build_stage2_actuator and build_stage2_testbench first.');
load_system(fullfile(here,[tb '.slx']));
load_system(fullfile(here,[am '.slx']));
act0 = get_param(tb,'ModelWorkspace').getVariable('act');
bench0 = get_param(tb,'ModelWorkspace').getVariable('bench');
cgOf = @(a,z) 2*z*sqrt(a.Kg*a.N^2*(a.Jm+a.JWG));
fprintf('model zeta_g %.3f, cg %.4f (recomputed %.4f)\n', act0.zeta_g, act0.cg, cgOf(act0,act0.zeta_g));

% ======================= S2-E1 damping ratio, joint held =======================
zs = [0.02 0.05 0.1 0.2]; amps = [10 100]; R1 = table(); L1 = struct();
for a = amps
  for z = zs
    act = act0; act.zeta_g = z; act.cg = cgOf(act0, z);
    T = 0.6; u = timeseries([0;0;a;a],[0;0.01;0.01;T]); w = timeseries([0;0],[0;T]);   % same step as test_stage2
    bench = bench0; bench.fixed = 1;
    ds = Simulink.SimulationData.Dataset; ds = ds.addElement(u,'tau_cmd_act'); ds = ds.addElement(w,'tau_cmd_ideal');
    in = Simulink.SimulationInput(tb); in = in.setExternalInput(ds);
    in = in.setVariable('act',act,'Workspace',tb); in = in.setVariable('bench',bench,'Workspace',tb);
    in = in.setModelParameter('StopTime',num2str(T));
    o = sim(in); t = o.j2_act_log.Time; L = rows2(o.j2_act_log.Data);
    tau = L(:,9); fin = mean(tau(t >= 0.5));
    x = struct('step_Nm',a,'zeta',z,'cg',act.cg,'tauJ_peak_Nm',max(tau),'tauJ_final_Nm',fin, ...
        'peak_over_final',max(tau)/fin,'defl_peak_mrad',1e3*max(abs(L(:,10))), ...
        'settle_2pct_s',settle(t,tau,fin,0.02,0.01),'iq_cmd_peak_A',max(abs(L(:,1))), ...
        'iq_peak_A',max(abs(L(:,2))),'vmag_peak_V',max(L(:,6)));
    oc = overcurrent_report(t, L(:,2), act.Imax); x.iq_over_Imax_ms = oc.time_over_ms;
    x.over_rep_peak_70Nm = max(tau) > 70; x.over_mom_peak_125Nm = max(tau) > 125;
    R1 = [R1; struct2table(x)]; %#ok<AGROW>
    L1.(sprintf('a%d_z%03d',a,round(z*1000))) = struct('t',t,'tau',tau);
  end
end
disp(R1); writetable(R1,fullfile(out,'stage2_eval_damping.csv'));
f = figure('Visible','off','Position',[50 50 1000 700]); tiledlayout(2,1);
for a = amps
  nexttile; hold on;
  for z = zs, s = L1.(sprintf('a%d_z%03d',a,round(z*1000))); plot(s.t, s.tau); end
  if a == 100, yline(70,'k--'); yline(125,'r--'); end
  grid on; xlim([0 0.4]); ylabel('\tau_J (N m)'); title(sprintf('S2-E1: joint held, %d N m step', a));
  lg = arrayfun(@(z) sprintf('\\zeta = %.2f', z), zs, 'UniformOutput', false);
  if a == 100, lg = [lg {'rep. peak 70','mom. peak 125'}]; end
  legend(lg,'Location','east');
end
xlabel('time (s)'); exportgraphics(f,fullfile(out,'stage2_eval_damping.png'),'Resolution',130); close(f);

% ======================= S2-E3 throw torque, joint motion imposed =======================
Tr = readtable(fullfile(here,'..','data','joint2_baseline_trace_1ms.csv'));
t = Tr.Time_s; tau = Tr.TorqueApplied_Nm; q = Tr.ActualPosition_rad; qd = Tr.ActualVelocity_rad_s;
qdd = gradient(qd, t);
cases = {'noFF_z0.05', 0, 0.05; 'FF_z0.05', 1, 0.05; 'FF_z0.02', 1, 0.02; 'FF_z0.20', 1, 0.20};
R3 = table(); L3 = struct();
for k = 1:size(cases,1)
    [nm, ff, z] = cases{k,:};
    act = act0; act.zeta_g = z; act.cg = cgOf(act0, z);
    act.theta_m0 = act.s*act.N*(q(1) + tau(1)/act.Kg); act.omega_m0 = act.s*act.N*qd(1);   % as j2_actuator_init
    cmd = tau + ff*act.Jr*qdd;
    ds = Simulink.SimulationData.Dataset;
    ds = ds.addElement(timeseries(cmd,t),'tau_cmd_J'); ds = ds.addElement(timeseries(q,t),'q_J');
    ds = ds.addElement(timeseries(qd,t),'qd_J');
    in = Simulink.SimulationInput(am); in = in.setExternalInput(ds);
    in = in.setVariable('act',act,'Workspace',am); in = in.setModelParameter('StopTime',num2str(t(end)));
    tic; o = sim(in); el = toc;
    tl = o.j2_act_log.Time; L = rows2(o.j2_act_log.Data);
    tJ = L(:,9); ref = interp1(t, tau, tl); e = tJ - ref; dtl = diff(tl);
    x = struct(); x.case = string(nm); x.feedforward = ff; x.zeta = z; x.sim_s = el;
    x.tauJ_peak_abs_Nm = max(abs(tJ)); x.tau_trace_peak_abs_Nm = max(abs(tau));
    x.tauJ_minus_trace_max_Nm = max(abs(e)); x.tauJ_minus_trace_max_t_s = tl(find(abs(e) == max(abs(e)),1));
    x.tauJ_minus_trace_rms_Nm = sqrt(sum(0.5*(e(1:end-1).^2 + e(2:end).^2).*dtl)/(tl(end)-tl(1)));
    x.defl_peak_mrad = 1e3*max(abs(L(:,10)));
    x.iq_peak_A = max(abs(L(:,2))); x.iq_cmd_peak_A = max(abs(L(:,1)));
    x.vmag_peak_V = max(L(:,6)); x.vmag_pct_of_limit = x.vmag_peak_V/act.Vmax*100;
    x.wm_peak_rpm = max(abs(L(:,7)))*60/(2*pi);
    oc = overcurrent_report(tl, L(:,2), act.Imax); x.iq_over_Imax_ms = oc.time_over_ms;
    x.Jr_qdd_peak_Nm = act.Jr*max(abs(qdd));
    R3 = [R3; struct2table(x)]; %#ok<AGROW>
    L3.(matlab.lang.makeValidName(nm)) = struct('t',tl,'tJ',tJ,'e',e,'iq',L(:,2),'v',L(:,6),'Vmax',act.Vmax);
    fprintf('%s done (%.1f s, %d pts)\n', nm, el, numel(tl));
end
disp(R3); writetable(R3,fullfile(out,'stage2_eval_throw.csv'));
f = figure('Visible','off','Position',[50 50 1100 1000]); tiledlayout(4,1);
a = L3.noFF_z0_05; b = L3.FF_z0_05;
nexttile; plot(t, tau, 'k', a.t, a.tJ, '--', b.t, b.tJ, ':'); grid on; ylabel('\tau (N m)');
legend('trace (ideal-torque command)','\tau_J no FF','\tau_J + J_r q̈ FF','Location','best'); title('S2-E3: throw torque through the actuator, joint motion imposed');
nexttile; plot(a.t, a.e, b.t, b.e, L3.FF_z0_02.t, L3.FF_z0_02.e, L3.FF_z0_20.t, L3.FF_z0_20.e); grid on;
ylabel('\tau_J - trace (N m)'); legend('no FF, \zeta 0.05','FF, \zeta 0.05','FF, \zeta 0.02','FF, \zeta 0.20','Location','best');
nexttile; plot(a.t, a.iq, b.t, b.iq); grid on; ylabel('i_q (A)'); legend('no FF','FF');
nexttile; plot(a.t, a.v, b.t, b.v); yline(a.Vmax,'r:'); grid on; ylabel('|v| (V)'); xlabel('time (s)'); legend('no FF','FF','V_{max} 24 V');
exportgraphics(f,fullfile(out,'stage2_eval_throw.png'),'Resolution',130); close(f);
close_system(tb,0); close_system(am,0);
end

function ts = settle(t, y, fin, band, t0)
out = abs(y - fin) > band*abs(fin);
k = find(out, 1, 'last');
if isempty(k), ts = 0; else, ts = t(min(k+1, numel(t))) - t0; end
end

function d = rows2(d)
if ndims(d) == 3, d = reshape(permute(d,[3 1 2]), size(d,3), []); end
end
