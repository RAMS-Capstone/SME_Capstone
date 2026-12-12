function R = run_stage3_j4(opts)
% RUN_STAGE3_J4  Joints 2 AND 4 driven by actuators vs ideal torque, slow point-to-point motion.
%
%   Same motion as run_stage3_actuator (p2p_input.mat: joint 2 +0.8 rad, joint 4 -0.8 rad, ball held,
%   8.5 s). Joint 4 now moves through its own actuator (build_stage3_j4, same hardware as joint 2).
%     ideal         Gen3_J2_ctc, ctc_Jr = 0                    reference (reused if it exists)
%     act_jr        Gen3_J2_act, joint 2 only                   reused from run_stage3_actuator if it exists
%     act24_jr      Gen3_J24_act, ctc_Jr = [0 Jr 0 Jr 0 0 0]   both rotors known to the CTC
%     act24_nojr4   Gen3_J24_act, ctc_Jr = [0 Jr 0 0 0 0 0]    CTC does NOT know the joint-4 rotor
%   Every actuator starts aligned (joint_actuator_init): tau_J(0) equals the first CTC torque.
%
%   Checks, per actuator (joints 2 and 4; the run stops with an error after writing the results):
%     start   max |tau_J - tau_cmd| over the first 50 ms < 0.5 N m
%     current peak |iq_cmd| < Imax (20.9 A)
%     voltage peak |v_dq|   < Vmax (12.47 V)
%     gear    peak |tau_J|  < 70 N m (CSG-17-100 repeated peak)
%   Reported (no threshold): tracking error per joint, deviation from ideal, cmd - applied torque.
%   Expected (1-DOF, predict_actuator_1dof.py 4): joint 4 alone ~0.002 mrad with ctc_Jr(4) on,
%   ~5.6 mrad without it (Jr = 0.249 is about M44, so it matters more than on joint 2).
%
%   opts fields (all optional)
%     cases       {'act24_jr','act24_nojr4'}
%     solver      model parameters merged into ode23t / MaxStep 1e-3 / RelTol 1e-4
%     stopTime    simulated seconds of the actuator runs (default 8.5), e.g. 2 for a quick look
%     convergence true: act24_jr again for the first 2 s with MaxStep 2e-4 / RelTol 1e-5
%   Needs  : Gen3_J24_act.slx (built here if missing), p2p_input.mat (made if missing)
%   Output : results/stage3_j4_compare.csv, .png, stage3_j4_convergence.csv,
%            results/p2p_<case>_metrics.csv / _out.mat
here = fileparts(mfilename('fullpath'));
if nargin < 1, opts = struct(); end
d = struct('cases', {{'act24_jr','act24_nojr4'}}, 'solver', struct(), 'stopTime', [], 'convergence', true);
fn = fieldnames(d);
for k = 1:numel(fn), if ~isfield(opts,fn{k}), opts.(fn{k}) = d.(fn{k}); end, end
ensure_stage3_model('Gen3_J24_act');
p2pMat = ensure_p2p_input();
S = load(p2pMat);
rd = fullfile(here,'results');

% ---------------- references ----------------
idealMat = fullfile(rd,'p2p_ctc_off_out.mat');
if ~isfile(idealMat)
    fprintf('ideal (Gen3_J2_ctc, ctc_Jr off) ... '); tk = tic;
    run_p2p_ideal(p2pMat, 'Gen3_J2_ctc', 'ctc_off');
    fprintf('done (%.0f s)\n', toc(tk));
else
    fprintf('ideal: reused %s\n', idealMat);
end
I = load(idealMat);
A2 = [];
a2Mat = fullfile(rd,'p2p_act_jr_out.mat');
if isfile(a2Mat), A2 = load(a2Mat); fprintf('act_jr (joint 2 only): reused %s\n', a2Mat); end

% ---------------- actuator runs ----------------
m = 'Gen3_J24_act';
if ~bdIsLoaded(m), load_system(fullfile(here,[m '.slx'])); end
mw = get_param(m,'ModelWorkspace');
a2 = mw.getVariable('act'); a4 = mw.getVariable('act4'); JrOn = mw.getVariable('ctc_Jr');
simP = struct('SolverName','ode23t', 'MaxStep','1e-3', 'RelTol','1e-4');
f = fieldnames(opts.solver); for k = 1:numel(f), simP.(f{k}) = opts.solver.(f{k}); end
simP.Refine = '1';
if ~isempty(opts.stopTime), simP.StopTime = num2str(opts.stopTime); end
C = struct([]);
for ic = 1:numel(opts.cases)
    tag = opts.cases{ic};
    switch tag
        case 'act24_jr',    jr = JrOn;
        case 'act24_nojr4', jr = JrOn; jr(4) = 0;
        otherwise, error('Unknown case %s', tag);
    end
    r = run_case(m, p2pMat, S, tag, jr, simP);
    fprintf('[%d/%d] %s done (%.0f s)\n', ic, numel(opts.cases), tag, r.runtime);
    if isempty(C), C = r; else, C(end+1) = r; end %#ok<AGROW>
end

% ---------------- metrics ----------------
eI = I.qr - I.q;
rows = {'ideal', 0, 0, 1e3*max(abs(eI(:,2))), 1e3*max(abs(eI(:,4))), 1e3*max(abs(eI),[],'all'), ...
        0, 0, 0, NaN, NaN, NaN, NaN, NaN, NaN, NaN, NaN, NaN, NaN};
if ~isempty(A2)
    e = A2.qr - A2.q; dev = A2.q - rs(I.t, I.q, A2.t);
    rows(end+1,:) = {'act_jr (joint 2 only)', 0.249, 0, 1e3*max(abs(e(:,2))), 1e3*max(abs(e(:,4))), ...
        1e3*max(abs(e),[],'all'), 1e3*max(abs(dev(:,2))), 1e3*max(abs(dev(:,4))), 1e3*max(abs(dev),[],'all'), ...
        max(abs(A2.act_log(:,1))), max(abs(A2.act_log(:,6))), max(abs(A2.act_log(:,9))), ...
        NaN, NaN, NaN, NaN, NaN, NaN, NaN};
end
okAll = true; msgs = {};
for ic = 1:numel(C)
    r = C(ic);
    dev = r.q - rs(I.t, I.q, r.t);
    [k2, ok2, m2] = actuator_checks(r, r.act_t, r.act_log, 2, a2);
    [k4, ok4, m4] = actuator_checks(r, r.act4_t, r.act4_log, 4, a4);
    okAll = okAll && ok2 && ok4; msgs = [msgs, m2, m4]; %#ok<AGROW>
    rows(end+1,:) = {r.tag, r.jr(2), r.jr(4), 1e3*max(abs(r.e(:,2))), 1e3*max(abs(r.e(:,4))), ...
        1e3*max(abs(r.e),[],'all'), 1e3*max(abs(dev(:,2))), 1e3*max(abs(dev(:,4))), 1e3*max(abs(dev),[],'all'), ...
        k2.iq, k2.v, k2.tau, k4.iq, k4.v, k4.tau, k4.cmdMinusApplied, k4.start, k4.rpm, r.runtime}; %#ok<AGROW>
end
T = cell2table(rows, 'VariableNames', {'Case','ctc_Jr2_kgm2','ctc_Jr4_kgm2','MaxErr_j2_mrad', ...
    'MaxErr_j4_mrad','MaxErr_all_mrad','DevFromIdeal_j2_mrad','DevFromIdeal_j4_mrad','DevFromIdeal_all_mrad', ...
    'J2_PeakIqCmd_A','J2_PeakV_V','J2_PeakTauJ_Nm','J4_PeakIqCmd_A','J4_PeakV_V','J4_PeakTauJ_Nm', ...
    'J4_MaxCmdMinusApplied_Nm','J4_StartMismatch_Nm','J4_PeakMotorSpeed_rpm','Runtime_s'});
disp(T);
writetable(T, fullfile(rd,'stage3_j4_compare.csv'));

% ---------------- figure ----------------
fg = figure('Visible','off','Position',[50 50 1100 1000]); tiledlayout(5,1);
col = lines(7);         % fixed colour per case in every panel: ideal 1, act_jr 2, cases 3...
nexttile; plot(I.t, 1e3*eI(:,2), 'LineWidth',2, 'Color',col(1,:)); hold on;
if ~isempty(A2), plot(A2.t, 1e3*(A2.qr(:,2) - A2.q(:,2)), ':', 'Color',col(2,:)); end
for ic = 1:numel(C), plot(C(ic).t, 1e3*C(ic).e(:,2), 'Color',col(2+ic,:)); end
ylabel('e_2 (mrad)'); grid on;
lg = {'ideal'}; if ~isempty(A2), lg{end+1} = 'act\_jr (J2 only)'; end
legend([lg, strrep({C.tag},'_','\_')], 'Location','best');
title('Actuators on joints 2 and 4, slow point-to-point: ideal torque vs actuators');
nexttile; plot(I.t, 1e3*eI(:,4), 'LineWidth',2, 'Color',col(1,:)); hold on;
if ~isempty(A2), plot(A2.t, 1e3*(A2.qr(:,4) - A2.q(:,4)), ':', 'Color',col(2,:)); end
for ic = 1:numel(C), plot(C(ic).t, 1e3*C(ic).e(:,4), 'Color',col(2+ic,:)); end
ylabel('e_4 (mrad)'); grid on;
nexttile; plot(I.t, I.tau(:,4), 'LineWidth',2, 'Color',col(1,:)); hold on;
for ic = 1:numel(C), plot(C(ic).act4_t, C(ic).act4_log(:,9), 'Color',col(2+ic,:)); end
ylabel('\tau_4 applied (N m)'); grid on;
nexttile; hold on;
for ic = 1:numel(C), plot(C(ic).act4_t, C(ic).act4_log(:,2), 'Color',col(2+ic,:)); end
ylabel('joint-4 i_q (A)'); grid on;
nexttile; hold on;
for ic = 1:numel(C), plot(C(ic).act4_t, 1e3*C(ic).act4_log(:,10), 'Color',col(2+ic,:)); end
ylabel('joint-4 gear deflection (mrad)'); xlabel('time (s)'); grid on;
exportgraphics(fg, fullfile(rd,'stage3_j4_compare.png'), 'Resolution',130); close(fg);

% ---------------- step-size check ----------------
Cv = [];
ia = find(strcmp({C.tag}, 'act24_jr'), 1);
if opts.convergence && ~isempty(ia)
    fine = simP; fine.MaxStep = '2e-4'; fine.RelTol = '1e-5';
    tEnd = 2; if ~isempty(opts.stopTime), tEnd = min(tEnd, opts.stopTime); end
    fine.StopTime = num2str(tEnd);
    F = run_case(m, p2pMat, S, 'act24_jr_fine', JrOn, fine);
    a = C(ia); tg = (0:1e-3:tEnd)';
    dq  = 1e3*max(abs(rs(a.t, a.q, tg) - rs(F.t, F.q, tg)), [], 'all');
    dq4 = 1e3*max(abs(rs(a.t, a.q(:,4), tg) - rs(F.t, F.q(:,4), tg)));
    dt4 = max(abs(rs(a.act4_t, a.act4_log(:,9), tg) - rs(F.act4_t, F.act4_log(:,9), tg)));
    Cv = table(tEnd, string(simP.MaxStep), dq4, dq, dt4, 'VariableNames', {'Window_s','MaxStep_used', ...
        'DiffQ4_mrad','DiffQall_mrad','DiffTauJ4_Nm'});
    disp(Cv); writetable(Cv, fullfile(rd,'stage3_j4_convergence.csv'));
    if dq >= 0.01
        warning('Step size matters: q changes by %.3g mrad with a 5x smaller step. Use a smaller MaxStep.', dq);
    end
end

R = struct('table', T, 'cases', C, 'convergence', Cv);
assert(okAll, 'Stage-3 joint-4 check failed:\n  %s', strjoin(msgs, '\n  '));
fprintf('PASS: both actuators start aligned and stay inside current, voltage and gear limits.\n');
end

function r = run_case(m, p2pMat, S, tag, jr, simP)
[act,  tau0] = joint_actuator_init(m, S, jr, 2, 'act');
[act4, ~   ] = joint_actuator_init(m, S, jr, 4, 'act4');
fprintf('%s: ctc_Jr(2) = %.3f, ctc_Jr(4) = %.3f, tau0(2) = %.3f, tau0(4) = %.3f N m ... ', ...
        tag, jr(2), jr(4), tau0(2), tau0(4));
tk = tic;
r = run_p2p_ideal(p2pMat, m, tag, struct('act', act, 'act4', act4, 'ctc_Jr', jr), simP);
assert(~isempty(r.act_log) && ~isempty(r.act4_log), 'j2_act_log / j4_act_log missing: rebuild with build_stage3_j4');
r.jr = jr; r.runtime = toc(tk);
end

function [k, ok, msgs] = actuator_checks(r, ta, L, J, a)
% L columns: iq_cmd iq id vd vq |v| wm Te tau_J deflection
tcm = rs(r.t, r.tcm(:,J), ta);
st = ta <= 0.05;
k = struct('start', max(abs(L(st,9) - tcm(st))), 'iq', max(abs(L(:,1))), 'v', max(abs(L(:,6))), ...
           'tau', max(abs(L(:,9))), 'cmdMinusApplied', max(abs(L(:,9) - tcm)), ...
           'rpm', max(abs(L(:,7)))*60/(2*pi));
c = { k.start < 0.5, sprintf('%s joint %d: start |tau_J - tau_cmd| = %.3g N m (>= 0.5)', r.tag, J, k.start);
      k.iq < a.Imax,  sprintf('%s joint %d: iq_cmd reaches the %.1f A limit', r.tag, J, a.Imax);
      k.v < a.Vmax,   sprintf('%s joint %d: |v| reaches the %.2f V limit', r.tag, J, a.Vmax);
      k.tau < 70,     sprintf('%s joint %d: gear torque %.1f N m above 70 N m', r.tag, J, k.tau) };
ok = all([c{:,1}]); msgs = c(~[c{:,1}], 2)';
end

function y = rs(t, d, tq)
[tu, iu] = unique(t, 'last');
y = interp1(tu, d(iu,:), tq, 'linear', 'extrap');
end
