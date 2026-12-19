function R = run_stage4_throw(opts)
% RUN_STAGE4_THROW  Stage 4: the baseline throw with joint-2 and joint-4 actuators.
%   Ball release velocity and landing point, ideal torque vs actuators.
%
%   Input : stage3_robot/baseline_input_decel.mat (0-4 s, throw 1.5-2.1 s, release t_release_plan = 2.1 s)
%   Cases (same names as predict_throw.py):
%     ideal         Gen3_J2_ctc,  ctc_Jr = 0                    ideal torque on every joint
%     act24_jr      Gen3_J24_act, ctc_Jr = [0 Jr 0 Jr 0 0 0]    24 V, Vmax 12.47 V
%     act24_nojr    Gen3_J24_act, ctc_Jr = 0                    CTC does not know either rotor
%     act24_jr_18V  Gen3_J24_act, as act24_jr with Vdc = 18 V   Vmax 9.35 V (joint 4 needs ~9.4 V)
%   Gear-friction cases (as act24_jr plus friction on joints 2 and 4, see predict_friction.py):
%     act24_fric        friction T0 = 2.9 Ncm + eta 0.7 (mu = 1/0.7 - 1), no compensation
%     act24_fric_ff     same friction, the drive feeds the same friction model forward (exact)
%     act24_fric_ff_err real friction larger (1.3 x 2.9 Ncm, eta 0.6), feed-forward assumes 2.9 Ncm + eta 0.7
%   They need actuator models built after the friction blocks were added (2026-12-15). Rebuild once:
%     cd stage2_actuator, build_stage2_actuator, cd ../stage3_robot, build_stage3_actuator, build_stage3_j4
%   Run them into their own files:  run_stage4_throw(struct('cases',{{'ideal','act24_jr','act24_fric',
%     'act24_fric_ff','act24_fric_ff_err'}},'outName','stage4_friction','convergence',false))
%   Joint-6 actuator and digital control (2026-12-16, docs/07, Python: predict_digital.py):
%     act246_jr     Gen3_J246_act, joints 2, 4, 6 actuators (joint 6: EC 32 flat + CSF-11-100), ctc_Jr all three
%     act246_nojr   same, ctc_Jr = 0
%     dig_ctc       Gen3_J246_dctc: act246_jr + digital CTC (1 kHz, 18-bit joint encoders, speed by backward
%                   difference, 1-sample delay), FOC continuous
%     dig_all       Gen3_J246_dig: dig_ctc + digital FOC (25 kHz, PWM average voltage, 1-period delay). Slow:
%                   the solver stops every 40 us
%     dig_ctc_noq / dig_ctc_16b / dig_ctc_20b   dig_ctc without quantization / with 16- or 20-bit encoders
%     dig_ctc_vel   dig_ctc, the CTC gets the true joint speed sampled every 1 ms instead of the backward
%                   difference (dig.speed_from_encoder = 0): separates the speed-estimate lag from the delay
%   Models are built on first use (ensure_stage3_model, build_stage4_digital). Run them into their own files:
%     run_stage4_throw(struct('cases',{{'ideal','act24_jr','act246_jr','dig_ctc','dig_all'}}, ...
%                             'outName','stage4_digital','convergence',false))
%   Every actuator starts aligned (stage3_robot/joint_actuator_init).
%   Ball mass study (2026-12-18, 희수, run_stage4_payload.m):
%     act246_fric     act246_jr + gear friction on joints 2, 4 (T0 2.9 Ncm) and 6 (T0 1.1 Ncm, CSF-11
%                     no-load starting torque as noted in j6_params), eta 0.7 (mu = 1/0.7 - 1), no compensation
%     act246_fric_ff  same friction, the drive feeds the same friction model forward
%     act246_fric24   act246_fric with the friction on joints 2 and 4 only (joint 6 actuator lossless)
%     act246_fric6    act246_fric with the friction on joint 6 only (joints 2, 4 lossless)
%                     (split of act246_fric by joint, 2026-12-19)
%     opts.ballMass / ballInertia            real ball (Subsystem/Inertia), default: as built (0.1 kg, 1.6e-5)
%     opts.ctcPayloadMass / ctcPayloadInertia ball the CTC knows (robotPayload), default: = real ball
%       (inertia default 1.6e-4*mass, the 2 cm sphere rule of make_payload_robot). Set per run with
%       SimulationInput; the .slx files are not changed.
%     opts.limitsAsRecord  true: current / voltage / gear limit crossings are recorded, not errors, and a
%       start misalignment above 0.5 N m in the first 50 ms falls back to the t = 0 sample (the 50 ms
%       value stays in J*_start_Nm). The ball-log checks stay errors. Default false (unchanged).
%   Gen3-limit throw (2026-12-18, 희수, run_stage4_gen3limit.m):
%     opts.inputMat  input file (name in stage4_throw/ or stage3_robot/, or a full path); default
%       stage3_robot/baseline_input_decel.mat (unchanged). make_time_scaled_input.m writes input_gen3limit.mat:
%       the same hand path played k times slower. If the file has t_throw_start_plan, the throw window
%       (error maximum, command noise, figure) starts there instead of 1.5 s.
%     act246_jr_18V  act246_jr with Vdc = 18 V on joints 2, 4 and 6 (one DC bus)
%
%   Release state, two ways (they must agree):
%     ball  - the plant's Ball Sensor logs (ball_pos, ball_vel, world frame). After release the ball
%             flies freely, so each sample in the first 0.1 s of flight is propagated back to
%             t_release with gravity and the results are averaged (spread is reported).
%     fk    - forward kinematics of robotToTest at q(t_release), qd(t_release):
%             end-effector origin position and J(q)*qd (the ball is welded at that origin).
%   Landing: ballistic flight (no drag) from the ball release state to the plane z = opts.zFloor
%   (default 0 = robot base plane), checked against the logged ball_pos crossing the same plane.
%
%   Checks (the run stops with an error after writing the results):
%     every case : ball and fk release speed agree within 5 mm/s (0.1 %); the logged ball near the plane lands
%                  within 1 mm of the ballistic landing (free flight, nothing else acts on the ball)
%     actuators  : start |tau_J - tau_cmd| < 0.5 N m in the first 50 ms, iq_cmd < Imax, gear < act.tau_lim
%                  (70 N m joints 2, 4; 11 N m joint 6),
%                  (friction cases: at the first sample only - an uncompensated friction torque is a real
%                  tau_J - tau_cmd difference from the first motion on, not a start misalignment;
%                  the 50 ms value is still reported as J4_start_Nm; digital cases too: the 1 ms torque
%                  steps and the encoder noise of the command are not followed instantly by the elastic gear,
%                  so tau_J - tau_cmd is up to ~0.85 N m from the first steps on, MATLAB 2026-12-16)
%                  |v| < Vmax for the 24 V cases (the 18 V case is expected to saturate: time reported)
%
%   opts fields (all optional)
%     cases       default {'ideal','act24_jr','act24_nojr','act24_jr_18V'}
%     stopTime    default 4 (the ball lands about 0.82 s after release, at 2.92 s)
%     zFloor      landing plane height in world z, default 0
%     solver      model parameters merged into ode23t / MaxStep 1e-3 / RelTol 1e-4 (actuator cases)
%     convergence true: act24_jr_18V again to 2.6 s with MaxStep 2e-4 / RelTol 1e-5
%     outName     result file names <outName>_compare.csv, <outName>.png (default 'stage4_throw')
%   Output (stage4_throw/results/):
%     stage4_throw_compare.csv   one row per case: release position/velocity/speed/angle, landing,
%                                differences to ideal, joint errors at release, actuator peaks
%     stage4_throw.png           joint 2/4/6 error, joint-4 voltage and current, ball flight
%     stage4_convergence.csv     step-size check
%     throw_<case>_out.mat       t, q, qd, tau, tcm, ball_t, ball_p, ball_v, act_t, act_log, act4_t, act4_log
%   Compare with the Python prediction results/predict_throw.csv (python stage4_throw/predict_throw.py).
here = fileparts(mfilename('fullpath'));
s3 = fullfile(here,'..','stage3_robot');
addpath(s3); addpath(fullfile(here,'..','stage1_motor'));
if nargin < 1, opts = struct(); end
d = struct('cases', {{'ideal','act24_jr','act24_nojr','act24_jr_18V'}}, 'stopTime', 4, 'zFloor', 0, ...
           'solver', struct(), 'convergence', true, 'outName', 'stage4_throw', ...
           'ballMass', [], 'ballInertia', [], 'ctcPayloadMass', [], 'ctcPayloadInertia', [], ...
           'limitsAsRecord', false, 'inputMat', '');
fn = fieldnames(d);
for k = 1:numel(fn), if ~isfield(opts,fn{k}), opts.(fn{k}) = d.(fn{k}); end, end
known = {'ideal','act24_jr','act24_nojr','act24_jr_18V','act24_fric','act24_fric_ff','act24_fric_ff_err', ...
         'act246_jr','act246_nojr','act246_jr_18V','act246_fric','act246_fric_ff','act246_fric24','act246_fric6','dig_ctc','dig_all','dig_ctc_noq','dig_ctc_16b','dig_ctc_20b','dig_ctc_vel'};
bad = setdiff(opts.cases, known);
assert(isempty(bad), 'Unknown case(s): %s. Known: %s', strjoin(bad, ', '), strjoin(known, ', '));
S = load(input_file(opts.inputMat, here, s3));
tr = S.t_release_plan;
ts = 1.5; if isfield(S,'t_throw_start_plan'), ts = S.t_throw_start_plan; end   % throw window start
rd = fullfile(here,'results'); if ~exist(rd,'dir'), mkdir(rd); end

actP = struct('SolverName','ode23t', 'MaxStep','1e-3', 'RelTol','1e-4', 'Refine','1');
f = fieldnames(opts.solver); for k = 1:numel(f), actP.(f{k}) = opts.solver.(f{k}); end

C = struct([]);
for ic = 1:numel(opts.cases)
    tag = opts.cases{ic};
    r = run_case(tag, S, opts, actP, s3);
    r = release_and_landing(r, tr, opts.zFloor);
    fprintf('[%d/%d] %-13s %5.0f s  release %.4f m/s at %.3f deg, landing x %.4f m y %.4f m\n', ic, ...
        numel(opts.cases), tag, r.runtime, r.rel.speed, r.rel.angle, r.land(1), r.land(2));
    save(fullfile(rd,['throw_' tag '_out.mat']), '-struct', 'r');
    if isempty(C), C = r; else, C(end+1) = r; end %#ok<AGROW>
end

% ---------------- table ----------------
I = C(find(strcmp({C.tag},'ideal'),1));
qref = @(t) rs(S.q_cmd.Time, rows7(S.q_cmd.Data), t);
okAll = true; msgs = {};
T = table();
for ic = 1:numel(C)
    r = C(ic);
    er = qref(tr).' - r.q_rel;
    th = r.t >= ts & r.t <= tr;
    e = qref(r.t) - r.q;
    row = table(string(r.tag), r.rel.p(1), r.rel.p(2), r.rel.p(3), r.rel.v(1), r.rel.v(2), r.rel.v(3), ...
        r.rel.speed, r.rel.angle, r.flight, r.land(1), r.land(2), ...
        'VariableNames', {'Case','rel_x_m','rel_y_m','rel_z_m','rel_vx_m_s','rel_vy_m_s','rel_vz_m_s', ...
        'rel_speed_m_s','rel_angle_deg','flight_s','land_x_m','land_y_m'});
    if ~isempty(I)
        dl = norm(r.land(1:2) - I.land(1:2))*sign(r.land(1) - I.land(1) + eps);
        row.dLand_vs_ideal_mm = 1e3*dl;
        row.dSpeed_vs_ideal_pct = 100*(r.rel.speed/I.rel.speed - 1);
    end
    row.e2_rel_mrad = 1e3*er(2); row.e4_rel_mrad = 1e3*er(4); row.e6_rel_mrad = 1e3*er(6);
    row.emax_throw_mrad = 1e3*max(abs(e(th,:)),[],'all');
    row.fk_vs_ball_speed_mm_s = 1e3*abs(r.fk.speed - r.rel.speed);
    row.ball_backfit_spread_mm_s = 1e3*r.rel.spread;
    row.logged_vs_ballistic_land_mm = 1e3*r.landLogErr;
    c1 = row.fk_vs_ball_speed_mm_s < 5 && (isnan(r.landLogErr) || r.landLogErr < 1e-3);
    if ~c1, msgs{end+1} = sprintf('%s: ball log and kinematics disagree (%.3g mm/s, landing %.3g mm)', ...
            r.tag, row.fk_vs_ball_speed_mm_s, row.logged_vs_ballistic_land_mm); end %#ok<AGROW>
    okAll = okAll && c1;
    [k2, ok2, m2] = actuator_checks(r, r.act_t, r.act_log, 2);
    [k4, ok4, m4] = actuator_checks(r, r.act4_t, r.act4_log, 4);
    [k6, ok6, m6] = actuator_checks(r, r.act6_t, r.act6_log, 6);
    okAll = okAll && ok2 && ok4 && ok6; msgs = [msgs, m2, m4, m6]; %#ok<AGROW>
    row.J2_iq_peak_A = k2.iq; row.J2_v_peak_V = k2.v; row.J2_tauJ_peak_Nm = k2.tau;
    row.J4_iq_peak_A = k4.iq; row.J4_v_peak_V = k4.v; row.J4_tauJ_peak_Nm = k4.tau;
    row.J4_vsat_ms = k4.vsat_ms; row.J4_start_Nm = k4.start; row.J4_rpm_peak = k4.rpm;
    row.J6_iq_peak_A = k6.iq; row.J6_v_peak_V = k6.v; row.J6_tauJ_peak_Nm = k6.tau;
    row.J6_start_Nm = k6.start; row.J6_rpm_peak = k6.rpm;
    % torque-command noise during the throw: RMS of tau_cmd minus its 11 ms moving average (1 ms grid)
    tg = (ts:1e-3:tr)'; tcg = rs(r.t, r.tcm(:,[2 4 6]), tg);
    nz = sqrt(mean((tcg - movmean(tcg, 11)).^2, 1));
    row.J2_cmd_noise_Nm = nz(1); row.J4_cmd_noise_Nm = nz(2); row.J6_cmd_noise_Nm = nz(3);
    row.runtime_s = r.runtime;
    T = [T; row]; %#ok<AGROW>
end
disp(T);
writetable(T, fullfile(rd,[opts.outName '_compare.csv']));

% ---------------- figure ----------------
fg = figure('Visible','off','Position',[50 50 1100 1250]); tiledlayout(6,1);
col = lines(7);
for jj = [2 4 6]
    nexttile; hold on;
    for ic = 1:numel(C)
        e = qref(C(ic).t) - C(ic).q;
        plot(C(ic).t, 1e3*e(:,jj), 'Color', col(ic,:));
    end
    xline(tr,'k:'); xlim([ts-0.1 tr+0.5]); grid on; ylabel(sprintf('e_%d (mrad)', jj));
    if jj == 2
        legend(strrep({C.tag},'_','\_'), 'Location','best');
        title(sprintf('Throw: %s (release at the dotted line)', strjoin(strrep({C.tag},'_','\_'), ', ')));
    end
end
nexttile; hold on;
for ic = 1:numel(C), if ~isempty(C(ic).act4_log), plot(C(ic).act4_t, C(ic).act4_log(:,6), 'Color', col(ic,:)); end, end
yline(0.9*24/sqrt(3), '--'); yline(0.9*18/sqrt(3), ':'); xline(tr,'k:'); xlim([ts-0.1 tr+0.5]); grid on;
ylabel('joint-4 |v| (V)');
nexttile; hold on;
for ic = 1:numel(C), if ~isempty(C(ic).act4_log), plot(C(ic).act4_t, C(ic).act4_log(:,2), 'Color', col(ic,:)); end, end
xline(tr,'k:'); xlim([ts-0.1 tr+0.5]); grid on; ylabel('joint-4 i_q (A)'); xlabel('time (s)');
nexttile; hold on;
for ic = 1:numel(C)
    r = C(ic); s = linspace(0, r.flight, 100)';
    P = r.rel.p(:)' + s*r.rel.v(:)' + 0.5*s.^2*[0 0 -9.81];
    plot(P(:,1), P(:,3), 'Color', col(ic,:));
    plot(r.land(1), opts.zFloor, 'o', 'Color', col(ic,:));
end
grid on; xlabel('x (m)'); ylabel('z (m)'); title('Ball flight after release');
exportgraphics(fg, fullfile(rd,[opts.outName '.png']), 'Resolution',130); close(fg);

% ---------------- step-size check ----------------
Cv = [];
ia = find(strcmp({C.tag}, 'act24_jr_18V'), 1);
if opts.convergence && ~isempty(ia)
    fine = actP; fine.MaxStep = '2e-4'; fine.RelTol = '1e-5';
    o2 = opts; o2.stopTime = tr + 0.5;                 % 2.6 s for the baseline input
    F = run_case('act24_jr_18V', S, o2, fine, s3);
    F = release_and_landing(F, tr, opts.zFloor);
    a = C(ia);
    Cv = table(string(actP.MaxStep), 1e3*abs(a.rel.speed - F.rel.speed), 1e3*norm(a.land(1:2) - F.land(1:2)), ...
        1e3*max(abs(a.q_rel - F.q_rel)), 'VariableNames', {'MaxStep_used','dSpeed_mm_s','dLand_mm','dQrel_mrad'});
    disp(Cv); writetable(Cv, fullfile(rd,'stage4_convergence.csv'));
    if Cv.dLand_mm >= 0.5
        warning('Step size matters: landing moves %.3g mm with a 5x smaller step. Use a smaller MaxStep.', Cv.dLand_mm);
    end
end

R = struct('table', T, 'cases', C, 'convergence', Cv);
assert(okAll, 'Stage-4 check failed:\n  %s', strjoin(msgs, '\n  '));
fprintf('PASS: release state consistent, actuators start aligned and stay inside current and gear limits.\n');
end

% =====================================================================================
function r = run_case(tag, S, opts, actP, s3)
switch tag
    case 'ideal',                      m = 'Gen3_J2_ctc';
    case {'act246_jr','act246_nojr','act246_jr_18V','act246_fric','act246_fric_ff','act246_fric24','act246_fric6'}
        m = 'Gen3_J246_act';
    case 'dig_all',                    m = 'Gen3_J246_dig';
    otherwise
        if startsWith(tag,'dig_ctc'),  m = 'Gen3_J246_dctc';
        else,                          m = 'Gen3_J24_act'; end
end
dig = startsWith(m, 'Gen3_J246_d');
if dig
    ensure_stage3_model('Gen3_J246_act');
    if ~isfile(fullfile(s3,[m '.slx'])), build_stage4_digital(strcmp(m,'Gen3_J246_dig')); end
else
    ensure_stage3_model(m);
end
j6 = startsWith(m, 'Gen3_J246');
if ~bdIsLoaded(m), load_system(fullfile(s3,[m '.slx'])); end
in = Simulink.SimulationInput(m);
for v = {'q_cmd','qd_cmd','qdd_cmd','t_release_plan'}, in = in.setVariable(v{1}, S.(v{1})); end
in = in.setModelParameter('StopTime', num2str(opts.stopTime));
ball = [];
if ~isempty(opts.ballMass) || ~isempty(opts.ctcPayloadMass)
    [in, ball, restorePayload] = set_ball(in, m, opts); %#ok<ASGLU>  restores robotPayload when run_case ends
end
if strcmp(tag,'ideal')
    jr = zeros(7,1);
    in = in.setVariable('ctc_Jr', jr, 'Workspace', m);
    in = in.setModelParameter('OutputOption','RefineOutputTimes', 'Refine','10');
else
    mw = get_param(m,'ModelWorkspace');
    jr = mw.getVariable('ctc_Jr'); jr = jr(:);           % [0 Jr 0 Jr 0 0 0] or [0 Jr2 0 Jr4 0 Jr6 0]
    if endsWith(tag,'_nojr'), jr = zeros(7,1); end
    [act,  tau0] = joint_actuator_init(m, S, jr, 2, 'act');
    [act4, ~   ] = joint_actuator_init(m, S, jr, 4, 'act4');
    if j6, [act6, ~] = joint_actuator_init(m, S, jr, 6, 'act6'); end
    if endsWith(tag,'_18V')
        act.Vdc = 18;  act.Vmax  = 0.9*act.Vdc/sqrt(3);
        act4.Vdc = 18; act4.Vmax = 0.9*act4.Vdc/sqrt(3);
        if j6, act6.Vdc = 18; act6.Vmax = 0.9*act6.Vdc/sqrt(3); end
    end
    if dig
        D = mw.getVariable('dig');
        bits = 18;
        if endsWith(tag,'_noq'), bits = Inf; elseif endsWith(tag,'_16b'), bits = 16; elseif endsWith(tag,'_20b'), bits = 20; end
        q0 = mw.getVariable('q0'); q0 = q0(:);
        D.enc_bits = bits;
        D.q_res = max(2*pi/2^bits, 1e-12);                 % "no quantization": 1e-12 rad steps
        D.q0q = round(q0/D.q_res)*D.q_res;
        D.tau0 = tau0;                                     % the delay line starts with the CTC output at t = 0
        D.speed_from_encoder = double(~endsWith(tag,'_vel'));
        if endsWith(tag,'_vel')
            assert(getSimulinkBlockHandle([m '/Speed_select']) > 0, ['%s has no Speed_select switch ' ...
                '(built before 2026-12-16). Delete stage3_robot/%s.slx to rebuild it.'], m, m);
        end
        in = in.setVariable('dig', D, 'Workspace', m);
        if ~isfield(act,'Ts_i'),  act.Ts_i  = 40e-6; end     % models built before j2_params had Ts_i
        if ~isfield(act4,'Ts_i'), act4.Ts_i = 40e-6; end
        if ~isfield(act6,'Ts_i'), act6.Ts_i = 40e-6; end
    end
    [fr, ff] = friction_case(tag);
    if any([fr ff])
        assert(~isempty(find_system(m, 'LookUnderMasks','all', 'Name','fric_torque')), ['%s has no friction ' ...
            'blocks (built before 2026-12-15). Rebuild: cd stage2_actuator; build_stage2_actuator; ' ...
            'cd ../stage3_robot; build_stage3_actuator; build_stage3_j4'], m);
    end
    if isfield(act, 'fric_T0') || any([fr ff])
        act.fric_T0 = fr(1);  act.fric_mu = fr(2);  act.ff_T0 = ff(1);  act.ff_mu = ff(2);
        act4.fric_T0 = fr(1); act4.fric_mu = fr(2); act4.ff_T0 = ff(1); act4.ff_mu = ff(2);
        if ~isfield(act, 'fric_weps'), act.fric_weps = 1; act4.fric_weps = 1; end
    end
    if j6 && startsWith(tag, 'act246_fric')                  % joint 6: its own T0, same mu rule
        [fr6, ff6] = friction_case_j6(tag);
        act6.fric_T0 = fr6(1); act6.fric_mu = fr6(2); act6.ff_T0 = ff6(1); act6.ff_mu = ff6(2);
        if ~isfield(act6, 'fric_weps'), act6.fric_weps = 1; end
    end
    in = in.setVariable('act', act, 'Workspace', m);
    in = in.setVariable('act4', act4, 'Workspace', m);
    if j6, in = in.setVariable('act6', act6, 'Workspace', m); end
    in = in.setVariable('ctc_Jr', jr, 'Workspace', m);
    f = fieldnames(actP); for k = 1:numel(f), in = in.setModelParameter(f{k}, actP.(f{k})); end
    fprintf('%s: ctc_Jr(2) %.3f, ctc_Jr(4) %.3f, ctc_Jr(6) %.4f, Vmax %.2f V, tau0(2) %.3f, tau0(4) %.3f N m ... ', ...
        tag, jr(2), jr(4), jr(6), act4.Vmax, tau0(2), tau0(4));
end
try   % do not open Mechanics Explorer (much faster, results unchanged); skip if the release lacks it
    get_param(m,'SimMechanicsOpenEditorOnUpdate');
    in = in.setModelParameter('SimMechanicsOpenEditorOnUpdate','off');
catch
end
tk = tic; out = sim(in); rt = toc(tk);

r = struct('tag', tag, 'model', m, 'jr', jr, 'runtime', rt, 'Vmax', NaN, 'Imax', NaN);
r.ball = ball; r.limitsAsRecord = opts.limitsAsRecord;
r.lim = nan(7,3);                                     % per joint: Vmax, Imax, gear torque limit
if ~strcmp(tag,'ideal')
    r.Vmax = act4.Vmax; r.Imax = act4.Imax;           % joint 4 (figure lines)
    L = {2, act; 4, act4}; if j6, L(end+1,:) = {6, act6}; end
    for i = 1:size(L,1)
        a = L{i,2}; tl = 70; if isfield(a,'tau_lim'), tl = a.tau_lim; end
        r.lim(L{i,1},:) = [a.Vmax a.Imax tl];
    end
end
r.t   = out.q_actual.Time;
r.q   = rows7(out.q_actual.Data);
r.qd  = rows7(out.qd_actual.Data);
r.tau = rs(out.tau_applied.Time, rows7(out.tau_applied.Data), r.t);
r.tcm = rs(out.tau_joint.Time, rows7(out.tau_joint.Data), r.t);
r.ball_t = out.ball_pos.Time; r.ball_p = rowsN(out.ball_pos.Data, 3);
r.ball_vt = out.ball_vel.Time; r.ball_v = rowsN(out.ball_vel.Data, 3);
[r.act_t, r.act_log]   = act_log(out, 'j2_act_log');
[r.act4_t, r.act4_log] = act_log(out, 'j4_act_log');
[r.act6_t, r.act6_log] = act_log(out, 'j6_act_log');
% kinematics for the fk release check
mw = get_param(m,'ModelWorkspace');
rb = copy(mw.getVariable('robotToTest')); rb.DataFormat = 'column';
r.robot = rb;
end

function f = input_file(name, here, s3)
if isempty(name), f = fullfile(s3,'baseline_input_decel.mat'); return, end
c = {name, fullfile(here,name), fullfile(s3,name)};
k = find(cellfun(@isfile, c), 1);
assert(~isempty(k), 'Input file not found: %s', name);
f = c{k};
end

function r = release_and_landing(r, tr, zf)
g = [0 0 -9.81];
r.q_rel  = rs(r.t, r.q, tr).';  r.q_rel = r.q_rel(:);
r.qd_rel = rs(r.t, r.qd, tr).'; r.qd_rel = r.qd_rel(:);
% (1) ball log: back-propagate free-flight samples in (tr, tr + 0.1] to tr
k = r.ball_vt > tr + 1e-6 & r.ball_vt <= tr + 0.1;
tau = r.ball_vt(k) - tr;
vb = r.ball_v(k,:) - tau*g;
kp = r.ball_t > tr + 1e-6 & r.ball_t <= tr + 0.1;
taup = r.ball_t(kp) - tr;
vfit = mean(vb, 1);
pb = r.ball_p(kp,:) - taup*vfit - 0.5*taup.^2*g;
rel.p = mean(pb, 1); rel.v = vfit;
rel.spread = max(vecnorm(vb - vfit, 2, 2));
rel.speed = norm(rel.v); rel.angle = atan2d(rel.v(3), hypot(rel.v(1), rel.v(2)));
r.rel = rel;
% (2) forward kinematics at q(tr), qd(tr)
ee = r.robot.BodyNames{end};
Tm = getTransform(r.robot, r.q_rel, ee);
Jg = geometricJacobian(r.robot, r.q_rel, ee);
fk.p = Tm(1:3,4).'; fk.v = (Jg(4:6,:)*r.qd_rel).'; fk.speed = norm(fk.v); fk.ee = ee;
r.fk = fk;
% landing: ballistic from the ball release state, and the logged ball crossing z = zf
a = 0.5*g(3); b = rel.v(3); c = rel.p(3) - zf;
r.flight = (-b - sqrt(b^2 - 4*a*c))/(2*a);
r.land = rel.p + rel.v*r.flight + 0.5*g*r.flight^2;
r.landLogErr = NaN;
after = find(r.ball_t > tr);
i1 = after(find(r.ball_p(after,3) < zf, 1));
if ~isempty(i1) && i1 > after(1)
    % last logged sample above the plane, propagated to the plane with its own logged velocity
    % (exact for free flight, whatever the solver step)
    i0 = i1 - 1; p0 = r.ball_p(i0,:); v0 = rs(r.ball_vt, r.ball_v, r.ball_t(i0));
    tf = (-v0(3) - sqrt(v0(3)^2 - 4*a*(p0(3) - zf)))/(2*a);
    pl = p0 + v0*tf + 0.5*g*tf^2;
    r.landLogErr = norm(pl(1:2) - r.land(1:2));
end
end

function [fr, ff] = friction_case(tag)
% [T0 (N m, motor side), mu] of the gear friction and of the drive's feed-forward for a case
T0 = 0.029;                  % HD CSG-2A catalogue Table 32.2: no-load starting torque, size 17, i = 100
mu = @(eta) 1/eta - 1;       % driving efficiency 1/(1 + mu), back-driving 1 - mu
switch tag
    case {'act24_fric','act246_fric','act246_fric24'}, fr = [T0 mu(0.7)]; ff = [0 0];
    case {'act24_fric_ff','act246_fric_ff'}, fr = [T0 mu(0.7)];     ff = [T0 mu(0.7)];
    case 'act24_fric_ff_err', fr = [1.3*T0 mu(0.6)]; ff = [T0 mu(0.7)];
    otherwise,                fr = [0 0];            ff = [0 0];
end
end

function [fr, ff] = friction_case_j6(tag)
% joint 6 (CSF-11-100): T0 = 1.1 Ncm, the no-load starting torque noted in j6_params (CSF catalogue
% Table 36, [M] there); mu as joints 2 and 4 (eta 0.7 assumed)
T0 = 0.011; mu = 1/0.7 - 1;
switch tag
    case {'act246_fric','act246_fric6'}, fr = [T0 mu]; ff = [0 0];
    case 'act246_fric_ff', fr = [T0 mu]; ff = [T0 mu];
    otherwise,             fr = [0 0];   ff = [0 0];
end
end

function [in, ball, restore] = set_ball(in, m, opts)
% Real ball (Subsystem/Inertia block) and the ball the CTC knows (robotPayload), for this run only.
% robotPayload is also put in the loaded model's workspace while the case runs, because
% joint_actuator_init computes the start torque tau0 from it; restore() puts the original back.
mw = get_param(m,'ModelWorkspace');
rp0 = mw.getVariable('robotPayload');
blk = [m '/Subsystem/Inertia'];
mb = opts.ballMass;    if isempty(mb), mb = str2double(get_param(blk,'Mass')); end
Ib = opts.ballInertia; if isempty(Ib), Ib = 1.6e-4*mb; end
mc = opts.ctcPayloadMass; if isempty(mc), mc = mb; end
Ic = opts.ctcPayloadInertia;
if isempty(Ic), if isempty(opts.ctcPayloadMass), Ic = Ib; else, Ic = 1.6e-4*mc; end, end
in = in.setBlockParameter(blk, 'Mass', num2str(mb, 17));
in = in.setBlockParameter(blk, 'MomentsOfInertia', mat2str([Ib Ib Ib], 17));
rp = make_payload_robot(mw.getVariable('robotToTest'), mc, Ic);
in = in.setVariable('robotPayload', rp, 'Workspace', m);
mw.assignin('robotPayload', rp);
restore = onCleanup(@() mw.assignin('robotPayload', rp0));
ball = struct('mass', mb, 'inertia', Ib, 'ctc_mass', mc, 'ctc_inertia', Ic);
end

function [k, ok, msgs] = actuator_checks(r, ta, L, J)
% L columns: iq_cmd iq id vd vq |v| wm Te tau_J deflection
k = struct('start',NaN,'iq',NaN,'v',NaN,'tau',NaN,'vsat_ms',NaN,'rpm',NaN);
ok = true; msgs = {};
if isempty(L), return; end
tcm = rs(r.t, r.tcm(:,J), ta);
st = ta <= 0.05;
Vmax = r.lim(J,1); Imax = r.lim(J,2); tlim = r.lim(J,3);
sat = L(:,6) >= Vmax - 1e-3;
dt = diff(ta);
k = struct('start', max(abs(L(st,9) - tcm(st))), 'iq', max(abs(L(:,1))), 'v', max(L(:,6)), ...
           'tau', max(abs(L(:,9))), 'vsat_ms', 1e3*sum(dt(sat(1:end-1))), ...
           'rpm', max(abs(L(:,7)))*60/(2*pi));
vOK = k.v < Vmax - 1e-3 || endsWith(r.tag, '_18V');
kst = k.start;
if startsWith(r.tag, 'act24_fric') || startsWith(r.tag, 'act246_fric') || startsWith(r.tag, 'dig_')
    kst = abs(L(1,9) - tcm(1));                                          % alignment at t = 0 only
end
rec = isfield(r,'limitsAsRecord') && r.limitsAsRecord;
if rec && kst >= 0.5, kst = abs(L(1,9) - tcm(1)); end   % payload study: 50 ms value kept in k.start
c = { kst < 0.5,      sprintf('%s joint %d: start |tau_J - tau_cmd| = %.3g N m (>= 0.5)', r.tag, J, kst);
      k.iq < Imax,    sprintf('%s joint %d: iq_cmd reaches the %.2f A limit', r.tag, J, Imax);
      vOK,            sprintf('%s joint %d: |v| reaches the %.2f V limit (%.1f ms)', r.tag, J, Vmax, k.vsat_ms);
      k.tau < tlim,   sprintf('%s joint %d: gear torque %.1f N m above %.0f N m', r.tag, J, k.tau, tlim) };
if rec, c(2:4,1) = {true}; end                          % limits recorded by the caller, not errors
ok = all([c{:,1}]); msgs = c(~[c{:,1}], 2)';
end

function [t, L] = act_log(out, name)
% actuator log (10 columns) or empty when the model has no such actuator
t = []; L = [];
if any(strcmp(out.who, name))
    ts = out.(name); t = ts.Time; L = squeeze(ts.Data);
    if size(L,1) ~= numel(t), L = L.'; end
end
end

function d = rows7(d), d = rowsN(d, 7); end

function d = rowsN(d, n)
% timeseries data [N x n] or [n x 1 x N] -> [N x n]
if ndims(d) == 3, d = reshape(permute(d,[3 1 2]), size(d,3), []); end
if size(d,2) ~= n && size(d,1) == n, d = d.'; end
end

function y = rs(t, d, tq)
% resample rows of d (on t) to times tq; duplicate time stamps dropped (last value kept)
[tu, iu] = unique(t, 'last');
y = interp1(tu, d(iu,:), tq, 'linear', 'extrap');
end
