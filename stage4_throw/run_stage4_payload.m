function P = run_stage4_payload(opts)
% RUN_STAGE4_PAYLOAD  Ball mass study (2026-12-18, 희수 + Claude Code; proposal "Payload Variation").
%   Two questions: (1) does the landing difference to ideal torque grow with the ball mass?
%                  (2) from which mass does an actuator reach a physical limit
%                      (iq command 20.9 A, |v| 12.47 V, gear 70 N m; joint 6: 1.15 A, 11 N m)?
%
%   Main runs (CTC knows the real ball, 24 V, Gen3_J246_act for the actuator drives):
%     drives  ideal        Gen3_J2_ctc, ideal torque              (run_stage4_throw case 'ideal')
%             act          joints 2, 4, 6 actuators, lossless, ctc_Jr on        ('act246_jr')
%             act_fric     act + gear friction (2.9 / 2.9 / 1.1 Ncm, eta 0.7), no compensation ('act246_fric')
%             act_fric_ff  act_fric + the same friction model fed forward        ('act246_fric_ff')
%     masses  0.05 0.1 0.2 0.5 1.0 kg, inertia 2/5*m*r^2 with r = 2 cm (1.6e-4*m), ball at the
%             end-effector origin as before
%   Reference runs (not main results):
%     unknown  real ball 0.5 kg, the CTC assumes 0.1 kg        - ideal, act
%     inertia  0.1 kg with r = 5 cm (1.0e-4) and 10 cm (4.0e-4), CTC knows it - ideal, act
%
%   Limits are RECORDED, not errors (opts.limitsAsRecord of run_stage4_throw): finding the mass that
%   crosses them is the point. The ball-log / kinematics and landing checks stay errors; a failed
%   group is written as a FAILED row and the others still run.
%   dLand_mm = landing difference to the ideal run with the same balls (main result);
%   dLandX_vs_1808_mm = land_x - 1.808 m (the 0.1 kg ideal landing of stage4_throw_compare.csv).
%
%   opts (optional): masses, drives (run_stage4_throw case names), refs (true), outName ('stage4_payload'),
%     runOpts (struct, extra run_stage4_throw options for every run, e.g. inputMat / stopTime for the
%     time-scaled Gen3-limit input; default none). dLandX_vs_1808_mm refers to the baseline input only.
%   Output (results/): stage4_payload_compare.csv, stage4_payload_dland.png, stage4_payload_limits.png,
%                      stage4_payload_landx.png
if nargin < 1, opts = struct(); end
d = struct('masses', [0.05 0.1 0.2 0.5 1.0], ...
           'drives', {{'ideal','act246_jr','act246_fric','act246_fric_ff'}}, 'refs', true, ...
           'outName', 'stage4_payload', 'runOpts', struct());
fn = fieldnames(d);
for k = 1:numel(fn), if ~isfield(opts,fn{k}), opts.(fn{k}) = d.(fn{k}); end, end
here = fileparts(mfilename('fullpath')); rd = fullfile(here,'results');
I0 = 1.6e-4;                                      % 2/5*(0.02 m)^2 per kg

G = {};                                           % {group, run_stage4_throw opts}
for m = opts.masses
    G(end+1,:) = {'main', struct('cases',{opts.drives},'ballMass',m,'ballInertia',I0*m)}; %#ok<AGROW>
end
if opts.refs
    G(end+1,:) = {'ref_unknown', struct('cases',{{'ideal','act246_jr'}},'ballMass',0.5,'ballInertia',I0*0.5, ...
                  'ctcPayloadMass',0.1,'ctcPayloadInertia',I0*0.1)};
    G(end+1,:) = {'ref_inertia', struct('cases',{{'ideal','act246_jr'}},'ballMass',0.1,'ballInertia',1.0e-4)};
    G(end+1,:) = {'ref_inertia', struct('cases',{{'ideal','act246_jr'}},'ballMass',0.1,'ballInertia',4.0e-4)};
end

T = table();
for ig = 1:size(G,1)
    o = G{ig,2}; o.convergence = false; o.limitsAsRecord = true; o.outName = 'tmp_payload_run';
    f = fieldnames(opts.runOpts); for k = 1:numel(f), o.(f{k}) = opts.runOpts.(f{k}); end
    fprintf('\n===== group %d/%d %s: ball %.3g kg (I %.3g), CTC %s =====\n', ig, size(G,1), G{ig,1}, ...
        o.ballMass, o.ballInertia, ctc_str(o));
    try
        R = run_stage4_throw(o);
        for ic = 1:numel(R.cases)
            T = [T; one_row(G{ig,1}, R.cases(ic), R.table(ic,:))]; %#ok<AGROW>
        end
    catch e
        fprintf(2, 'group %d FAILED: %s\n', ig, e.message);
        for c = o.cases
            x = empty_row(); x.Group = string(G{ig,1}); x.Case = string(c{1}); x.Drive = drive_name(c{1});
            x.ball_kg = o.ballMass; x.ball_I_kgm2 = o.ballInertia; x.Status = "FAILED: " + string(e.message);
            T = [T; x]; %#ok<AGROW>
        end
    end
end
for f = {'_compare.csv','.png'}                   % per-group scratch files of run_stage4_throw
    p = fullfile(rd, ['tmp_payload_run' f{1}]); if isfile(p), delete(p); end
end

% landing difference of the reference runs to the main ideal run with the same real ball
T.dLand_vs_main_ideal_mm = nan(height(T),1);
Mi = T(T.Group == "main" & T.Drive == "ideal" & T.Status == "ok", :);
for i = 1:height(T)
    j = find(abs(Mi.ball_kg - T.ball_kg(i)) < 1e-12 & abs(Mi.ball_I_kgm2 - T.ball_I_kgm2(i)) < 1e-15, 1);
    if ~isempty(j) && T.Status(i) == "ok"
        T.dLand_vs_main_ideal_mm(i) = 1e3*norm([T.land_x_m(i) T.land_y_m(i)] - [Mi.land_x_m(j) Mi.land_y_m(j)]) ...
            * sign(T.land_x_m(i) - Mi.land_x_m(j) + eps);
    end
end
disp(T(:, {'Group','Drive','ball_kg','ctc_kg','land_x_m','dLand_mm','J2_iqcmd_peak_A','J2_tau_peak_Nm', ...
           'J6_iqcmd_peak_A','J6_tau_peak_Nm','any_limit','Status'}));
writetable(T, fullfile(rd, [opts.outName '_compare.csv']));
plots(T, rd, opts.outName);
P = T;
end

% ======================================================================================
function x = one_row(group, r, tr)
x = empty_row();
x.Group = string(group); x.Case = string(r.tag); x.Drive = drive_name(r.tag); x.Model = string(r.model);
b = r.ball;
x.ball_kg = b.mass; x.ball_I_kgm2 = b.inertia; x.ctc_kg = b.ctc_mass; x.ctc_I_kgm2 = b.ctc_inertia;
x.Friction = fric_str(r.tag);
if strcmp(r.tag,'ideal'), x.Vdc_V = NaN; x.Solver = "model settings, Refine 10";
else, x.Vdc_V = 24; x.Solver = "ode23t MaxStep 1e-3 RelTol 1e-4"; end
x.rel_speed_m_s = tr.rel_speed_m_s; x.rel_angle_deg = tr.rel_angle_deg;
x.land_x_m = tr.land_x_m; x.land_y_m = tr.land_y_m;
x.dLand_mm = tr.dLand_vs_ideal_mm; x.dLandX_vs_1808_mm = 1e3*(tr.land_x_m - 1.808);
x.e2_rel_mrad = tr.e2_rel_mrad; x.e4_rel_mrad = tr.e4_rel_mrad; x.e6_rel_mrad = tr.e6_rel_mrad;
x.fk_vs_ball_speed_mm_s = tr.fk_vs_ball_speed_mm_s; x.logged_vs_ballistic_land_mm = tr.logged_vs_ballistic_land_mm;
anyL = false;
L = {2, r.act_t, r.act_log; 4, r.act4_t, r.act4_log; 6, r.act6_t, r.act6_log};
for i = 1:3
    J = L{i,1}; t = L{i,2}; A = L{i,3}; p = sprintf('J%d_', J);
    if isempty(A), continue; end
    Vmax = r.lim(J,1); Imax = r.lim(J,2); tlim = r.lim(J,3);
    dt = diff(t); tm = @(mask) 1e3*sum(dt(mask(1:end-1)));
    oc = overcurrent_report(t, A(:,2), Imax);                       % measured iq above the limit
    tcm = interp1u(r.t, r.tcm(:,J), t);
    x.([p 'iqcmd_peak_A']) = max(abs(A(:,1)));
    x.([p 'iqcmd_at_limit_ms']) = tm(abs(A(:,1)) >= Imax - 1e-6);  % command clipped at Imax
    x.([p 'iq_peak_A']) = oc.max_abs_iq_A; x.([p 'iq_over_ms']) = oc.time_over_ms;
    x.([p 'v_peak_V']) = max(A(:,6)); x.([p 'vsat_ms']) = tm(A(:,6) >= Vmax - 1e-3);
    x.([p 'tau_peak_Nm']) = max(abs(A(:,9))); x.([p 'tau_over_ms']) = tm(abs(A(:,9)) >= tlim);
    x.([p 'start50_Nm']) = max(abs(A(t <= 0.05,9) - tcm(t <= 0.05)));
    x.([p 'start0_Nm']) = abs(A(1,9) - tcm(1));
    hit = x.([p 'iqcmd_peak_A']) >= Imax - 1e-6 || x.([p 'v_peak_V']) >= Vmax - 1e-3 || x.([p 'tau_peak_Nm']) >= tlim;
    x.([p 'limit']) = hit; anyL = anyL || hit;
end
x.any_limit = anyL; x.runtime_s = r.runtime; x.Status = "ok";
end

function x = empty_row()
s = {'Group','Case','Drive','Model','Friction','Solver','Status'};
n = {'ball_kg','ball_I_kgm2','ctc_kg','ctc_I_kgm2','Vdc_V','rel_speed_m_s','rel_angle_deg','land_x_m', ...
     'land_y_m','dLand_mm','dLandX_vs_1808_mm','e2_rel_mrad','e4_rel_mrad','e6_rel_mrad', ...
     'fk_vs_ball_speed_mm_s','logged_vs_ballistic_land_mm'};
x = struct();
for k = 1:numel(s), x.(s{k}) = ""; end
for k = 1:numel(n), x.(n{k}) = NaN; end
for J = [2 4 6]
    for f = {'iqcmd_peak_A','iqcmd_at_limit_ms','iq_peak_A','iq_over_ms','v_peak_V','vsat_ms', ...
             'tau_peak_Nm','tau_over_ms','start50_Nm','start0_Nm'}
        x.(sprintf('J%d_%s', J, f{1})) = NaN;
    end
    x.(sprintf('J%d_limit', J)) = false;
end
x.any_limit = false; x.runtime_s = NaN;
x = struct2table(x);
end

function s = drive_name(tag)
switch tag
    case 'ideal', s = "ideal"; case 'act246_jr', s = "act";
    case 'act246_fric', s = "act_fric"; case 'act246_fric_ff', s = "act_fric_ff";
    case 'act246_fric24', s = "act_fric24"; case 'act246_fric6', s = "act_fric6";
    otherwise, s = string(tag);
end
end

function s = fric_str(tag)
switch tag
    case 'act246_fric',    s = "T0 2.9/2.9/1.1 Ncm (J2/J4/J6), eta 0.7, no ff";
    case 'act246_fric_ff', s = "T0 2.9/2.9/1.1 Ncm (J2/J4/J6), eta 0.7, same model ff";
    case 'act246_fric24',  s = "T0 2.9/2.9/0 Ncm (J2/J4/J6), eta 0.7 on J2/J4, no ff";
    case 'act246_fric6',   s = "T0 0/0/1.1 Ncm (J2/J4/J6), eta 0.7 on J6, no ff";
    otherwise,             s = "none";
end
end

function s = ctc_str(o)
if isfield(o,'ctcPayloadMass'), s = sprintf('%.3g kg', o.ctcPayloadMass); else, s = 'knows it'; end
end

function y = interp1u(t, v, tq)
[tu, iu] = unique(t, 'last'); y = interp1(tu, v(iu), tq, 'linear', 'extrap');
end

function plots(T, rd, name)
M = T(T.Group == "main" & T.Status == "ok", :);
dr = unique(M.Drive, 'stable').'; nd = numel(dr);           % drives in run order (ideal first)
col = lines(nd); mk = repmat({'o','s','^','d','v','>','<','p'}, 1, 2);
na = find(dr ~= "ideal");                                  % actuator drives
% (1) mass vs landing difference to ideal
f = figure('Visible','off','Position',[50 50 800 500]); hold on;
for i = na
    s = M(M.Drive == dr(i), :); s = sortrows(s,'ball_kg');
    plot(s.ball_kg, s.dLand_mm, ['-' mk{i}], 'Color', col(i,:), 'DisplayName', strrep(dr(i),'_','\_'));
end
grid on; set(gca,'XScale','log'); xlabel('ball mass (kg)'); ylabel('\Delta landing vs ideal, same ball (mm)');
legend('Location','best'); title('Ball mass vs landing difference (CTC knows the ball, 24 V)');
exportgraphics(f, fullfile(rd,[name '_dland.png']), 'Resolution',130); close(f);
% (2) mass vs iq command / gear torque peaks, joints 2 and 6, with limits
f = figure('Visible','off','Position',[50 50 1000 750]); tiledlayout(2,2);
spec = {'J2_iqcmd_peak_A', 20.9, 'joint 2 i_q command peak (A)'; 'J2_tau_peak_Nm', 70, 'joint 2 gear torque peak (N m)';
        'J6_iqcmd_peak_A', 1.15, 'joint 6 i_q command peak (A)'; 'J6_tau_peak_Nm', 11, 'joint 6 gear torque peak (N m)'};
for k = 1:4
    nexttile; hold on;
    for i = na
        s = M(M.Drive == dr(i), :); s = sortrows(s,'ball_kg');
        plot(s.ball_kg, s.(spec{k,1}), ['-' mk{i}], 'Color', col(i,:), 'DisplayName', strrep(dr(i),'_','\_'));
    end
    yline(spec{k,2}, 'r--', 'limit', 'HandleVisibility','off');
    grid on; set(gca,'XScale','log'); xlabel('ball mass (kg)'); ylabel(spec{k,3});
    if k == 1, legend('Location','northwest'); end
end
exportgraphics(f, fullfile(rd,[name '_limits.png']), 'Resolution',130); close(f);
% (3) mass vs landing x
f = figure('Visible','off','Position',[50 50 800 500]); hold on;
for i = 1:nd
    s = M(M.Drive == dr(i), :); s = sortrows(s,'ball_kg');
    plot(s.ball_kg, s.land_x_m, ['-' mk{i}], 'Color', col(i,:), 'DisplayName', strrep(dr(i),'_','\_'));
end
grid on; set(gca,'XScale','log'); xlabel('ball mass (kg)'); ylabel('landing x (m)'); legend('Location','best');
title('Ball mass vs landing x');
exportgraphics(f, fullfile(rd,[name '_landx.png']), 'Resolution',130); close(f);
end
