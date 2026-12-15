function T = run_stage1_e4(opts)
% RUN_STAGE1_E4  E4: drive the stage-1 motor with the baseline throw (joint 2), 24 V and 18 V.
%   Rebuilt 2026-12-15 from the description in results/README.md (the script that produced
%   results/stage1_e4_summary.csv on 2026-12-02 is not in the repository). Run it and compare:
%   the committed summary has iq_cmd peak 10.04 A, |v| peak 8.08 V (t = 2.075 s), no voltage limit.
%
%   Conversion (same as analysis/candidate_sizing_j2.py), per 1 ms sample of the joint-2 trace:
%     alpha   = d(qd)/dt (numerical gradient)
%     T_load  = tau/(N*eta_f) when driving (P = tau*qd > 1e-3 W), tau*eta_b/N when regenerating,
%               tau/(N*eta_f) when static
%     Tm      = T_load + (Jm + J_WG)*N*alpha             (motor-side rotor + wave generator inertia)
%     iq_cmd  = s*Tm/Kt,  wm = s*N*qd                      (stage-2 sign convention, s = -1)
%   Fed into J2_PMSM_Stage1 with free_rotor = 0 (speed imposed). The input ports have Interpolate off,
%   so each 1 ms sample is held until the next one.
%
%   opts fields (optional)
%     eta     [eta_f eta_b], default [0.7 0.7] (2026-12-02 E4). [1 1] = lossless, the same torque-to-
%             current conversion as the stage-2..4 actuator models (no gear friction there).
%     trace   default ../data/joint2_baseline_trace_1ms.csv
%     tag     output name, default 'stage1_e4_rerun' -> results/<tag>_summary.csv, <tag>_throw_drive.png
%             (the 2026-12-02 files stage1_e4_summary.csv / stage1_e4_throw_drive.png are kept for comparison)
%
%   Summary columns: case, Vdc, Vmax, iq_cmd peak / RMS, iq tracking error (max, RMS, max away from
%   command steps), |v| peak (V, % of limit, time), time on the voltage limit, max |iq| (overcurrent
%   monitor), number and times of command steps (|d iq_cmd| > 1 A per sample).
here = fileparts(mfilename('fullpath'));
if nargin < 1, opts = struct(); end
d = struct('eta', [0.7 0.7], 'trace', fullfile(here,'..','data','joint2_baseline_trace_1ms.csv'), ...
           'tag', 'stage1_e4_rerun');
f = fieldnames(d); for k = 1:numel(f), if ~isfield(opts,f{k}), opts.(f{k}) = d.(f{k}); end, end
rd = fullfile(here,'results'); if ~exist(rd,'dir'), mkdir(rd); end
m = 'J2_PMSM_Stage1';
if ~bdIsLoaded(m)
    if exist(m, 'file') == 4, load_system(m);
    elseif isfile(fullfile(rd,[m '.slx'])), load_system(fullfile(rd,[m '.slx']));
    else, build_stage1_pmsm; load_system(m); end
end

D = readtable(opts.trace);
t = D.Time_s; tau = D.TorqueApplied_Nm; w = D.ActualVelocity_rad_s;
p0 = j2_params();
alpha = gradient(w, t);
P = tau.*w;
drive = P > 1e-3; regen = P < -1e-3;
Tload = tau/(p0.N*opts.eta(1));
Tload(regen) = tau(regen)*opts.eta(2)/p0.N;
Tm = Tload + (p0.Jm + p0.JWG)*p0.N*alpha;
iq_cmd = p0.s*Tm/p0.Kt;
wm = p0.s*p0.N*w;
steps = find(abs(diff(iq_cmd)) > 1) + 1;             % efficiency switch drive <-> regen gives a jump

rows = {}; f1 = figure('Visible','off','Position',[50 50 1100 800]); tiledlayout(3,1);
for vdc = [24 18]
    p = p0; p.Vdc = vdc; p.Vmax = 0.9*vdc/sqrt(3);
    u1 = setinterpmethod(timeseries(iq_cmd, t),'zoh');
    u2 = setinterpmethod(timeseries(wm, t),'zoh');
    ds = Simulink.SimulationData.Dataset; ds = ds.addElement(u1,'iq_cmd'); ds = ds.addElement(u2,'wm_imposed');
    in = Simulink.SimulationInput(m); in = in.setExternalInput(ds);
    in = in.setVariable('free_rotor', 0, 'Workspace', m);
    in = in.setVariable('p', p, 'Workspace', m);
    in = in.setModelParameter('StopTime', num2str(t(end)));
    tk = tic; out = sim(in); rt = toc(tk);
    tl = out.stage1_log.Time; L = out.stage1_log.Data;
    iq = L(:,2); iqr = L(:,8); vmag = L(:,11); vqr = L(:,10); vdr = L(:,9);
    err = iqr - iq;
    near = false(size(tl));
    for k = steps(:)', near = near | abs(tl - t(k-1)) <= 2e-3; end
    [vpk, iv] = max(vmag);
    lim = hypot(vdr, vqr) > p.Vmax + 1e-6;
    dtl = diff(tl);
    oc = overcurrent_report(tl, iq, p.Imax);
    rows(end+1,:) = {sprintf('%dV',vdc), vdc, p.Vmax, opts.eta(1), opts.eta(2), rt, numel(tl), ...
        max(abs(iqr)), sqrt(mean(iq_cmd.^2)), max(abs(err)), sqrt(trapz(tl, err.^2)/(tl(end)-tl(1))), ...
        max([0; abs(err(~near))]), numel(steps), strjoin(compose('%.3f', t(steps-1)'), ' '), ...
        vpk, 100*vpk/p.Vmax, tl(iv), 1e3*sum(dtl(lim(1:end-1))), oc.max_abs_iq_A, oc.time_over_ms}; %#ok<AGROW>
    nexttile(1); hold on; plot(tl, iq, 'DisplayName', sprintf('iq %d V', vdc));
    nexttile(2); hold on; plot(tl, vmag, 'DisplayName', sprintf('|v| %d V', vdc)); yline(p.Vmax, ':');
    nexttile(3); hold on; plot(tl, err, 'DisplayName', sprintf('iq_{ref} - iq %d V', vdc));
end
nexttile(1); plot(t, iq_cmd, 'k:', 'DisplayName', 'iq_{cmd}'); grid on; ylabel('A'); legend('Location','best');
title(sprintf('E4: baseline throw (joint 2) into the stage-1 motor, \\eta_f = %.2g, \\eta_b = %.2g', opts.eta));
nexttile(2); grid on; ylabel('V'); legend('Location','best');
nexttile(3); grid on; ylabel('A'); xlabel('time (s)'); legend('Location','best');
exportgraphics(f1, fullfile(rd,[opts.tag '_throw_drive.png']), 'Resolution', 130); close(f1);
T = cell2table(rows, 'VariableNames', {'case','Vdc','Vmax_V','eta_f','eta_b','sim_s','n_points', ...
    'iq_cmd_peak_A','iq_cmd_rms_A','iq_err_max_A','iq_err_rms_A','iq_err_max_excl_steps_A', ...
    'n_cmd_steps','cmd_step_times_s','vmag_max_V','vmag_max_pct_of_limit','vmag_max_t_s', ...
    'vlimit_active_ms','oc_max_abs_iq_A','oc_time_over_ms'});
disp(T);
writetable(T, fullfile(rd,[opts.tag '_summary.csv']));
end
