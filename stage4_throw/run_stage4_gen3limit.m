function G = run_stage4_gen3limit(opts)
% RUN_STAGE4_GEN3LIMIT  Throw inside the Kinova Gen3 joint limits by playing the same hand path slower
%   (2026-12-18, 희수 + Claude Code). The baseline input (stage3_robot/baseline_input_decel.mat) needs
%   up to 3.23 rad/s and 12 rad/s^2 (joint 4), about twice the Gen3 large-actuator limits (docs/06).
%   make_time_scaled_input.m stretches time by k (smallest k, rounded up to 0.05, that keeps every joint
%   command inside the limits; it writes input_gen3limit.mat). The hand path, joints and gains are unchanged.
%
%   Both inputs run the same cases with the same code (ball 0.1 kg as built, the CTC knows it, 24 V):
%     ideal          ideal torque (Gen3_J2_ctc)
%     act246_jr      joints 2, 4, 6 actuators, the CTC knows the rotor inertia
%     act246_nojr    same, ctc_Jr = 0
%     act246_fric    gear friction 2.9 / 2.9 / 1.1 Ncm + eta 0.7, no compensation (ball mass study rule)
%     act246_fric_ff same friction fed forward
%     act246_jr_18V  act246_jr with Vdc = 18 V on joints 2, 4, 6
%   The stage-4 checks of run_stage4_throw are unchanged (opts.limitsAsRecord false): a failed check is
%   reported here (Status column) and the other input still runs.
%   Gen3 limit check on the ideal-torque runs: actual joint speed, acceleration (1 ms differences of the
%   resampled speed) and applied torque vs the limits in make_time_scaled_input.m (help there for the source).
%
%   opts (optional): k ([] = automatic), cases, stopTime ([] = k*2.1 + 1.5 s for the scaled input;
%     the baseline input keeps 4 s), payload (false: true also runs the mass subset 0.1/0.5/1.0 kg x
%     ideal/act246_jr/act246_fric on the scaled input through run_stage4_payload)
%   Output (results/): stage4_gen3limit_compare.csv (one row per input and case),
%     stage4_gen3limit_dland.csv (baseline vs scaled side by side), stage4_gen3limit_limits.csv (ideal runs vs
%     Gen3 limits, per input and joint), stage4_gen3limit_input_limits.csv (from make_time_scaled_input),
%     stage4_gen3limit_dland.png, stage4_gen3limit_limits.png, stage4_gen3limit_flight.png,
%     (payload) stage4_gen3limit_payload_compare.csv + its figures
if nargin < 1, opts = struct(); end
d = struct('k', [], 'cases', {{'ideal','act246_jr','act246_nojr','act246_fric','act246_fric_ff','act246_jr_18V'}}, ...
           'stopTime', [], 'payload', false);
fn = fieldnames(d);
for k = 1:numel(fn), if ~isfield(opts,fn{k}), opts.(fn{k}) = d.(fn{k}); end, end
here = fileparts(mfilename('fullpath')); rd = fullfile(here,'results');
addpath(here);

info = make_time_scaled_input(opts.k);
k = info.k;
st = opts.stopTime; if isempty(st), st = k*2.1 + 1.5; end
inp = {'baseline', '', 4; 'scaled', 'input_gen3limit.mat', st};
fprintf('k = %.2f (needed %.4f), scaled input: release %.3f s, stop time %.3f s\n', k, info.k_needed, k*2.1, st);

T = table(); D = struct();
for ii = 1:size(inp,1)
    o = struct('cases', {opts.cases}, 'convergence', false, 'outName', 'tmp_gen3limit_run', ...
               'inputMat', inp{ii,2}, 'stopTime', inp{ii,3});
    fprintf('\n===== input %s (stop %.3f s) =====\n', inp{ii,1}, inp{ii,3});
    status = "ok";
    try
        run_stage4_throw(o);
    catch e
        status = "CHECK FAILED: " + string(e.message);
        fprintf(2, 'input %s: %s\n', inp{ii,1}, e.message);
    end
    f = fullfile(rd,'tmp_gen3limit_run_compare.csv');
    if ~isfile(f), error('No result table for input %s (%s)', inp{ii,1}, status); end
    Ti = readtable(f, 'TextType','string');
    Ti = addvars(Ti, repmat(string(inp{ii,1}), height(Ti), 1), repmat(k*(ii==2) + (ii==1), height(Ti), 1), ...
        'Before', 1, 'NewVariableNames', {'Input','k'});
    Ti.Status = repmat(status, height(Ti), 1);
    if status ~= "ok"                                  % mark the rows that the message names
        for j = 1:height(Ti), if ~contains(status, Ti.Case(j) + ":"), Ti.Status(j) = "ok (other case failed)"; end, end
    end
    T = [T; Ti]; %#ok<AGROW>
    for c = opts.cases                                 % keep the logs needed for limits and figures
        S = load(fullfile(rd, ['throw_' c{1} '_out.mat']), 't','q','qd','tau','rel','land','flight','tag');
        D.(inp{ii,1}).(c{1}) = S;
    end
end
for f = {'_compare.csv','.png'}
    p = fullfile(rd, ['tmp_gen3limit_run' f{1}]); if isfile(p), delete(p); end
end
writetable(T, fullfile(rd,'stage4_gen3limit_compare.csv'));

% ---------------- baseline vs scaled ----------------
B = T(T.Input == "baseline", :); Sc = T(T.Input == "scaled", :);
W = table();
for c = opts.cases
    b = B(B.Case == c{1}, :); s = Sc(Sc.Case == c{1}, :);
    if isempty(b) || isempty(s), continue; end
    W = [W; table(string(c{1}), b.land_x_m, s.land_x_m, b.rel_speed_m_s, s.rel_speed_m_s, ...
        b.rel_angle_deg, s.rel_angle_deg, b.dLand_vs_ideal_mm, s.dLand_vs_ideal_mm, ...
        s.dLand_vs_ideal_mm ./ b.dLand_vs_ideal_mm, b.e2_rel_mrad, s.e2_rel_mrad, b.e4_rel_mrad, s.e4_rel_mrad, ...
        b.e6_rel_mrad, s.e6_rel_mrad, ...
        'VariableNames', {'Case','land_x_base_m','land_x_scaled_m','speed_base_m_s','speed_scaled_m_s', ...
        'angle_base_deg','angle_scaled_deg','dLand_base_mm','dLand_scaled_mm','dLand_ratio', ...
        'e2_base_mrad','e2_scaled_mrad','e4_base_mrad','e4_scaled_mrad','e6_base_mrad','e6_scaled_mrad'})]; %#ok<AGROW>
end
disp(W); writetable(W, fullfile(rd,'stage4_gen3limit_dland.csv'));

% ---------------- Gen3 limits of the ideal-torque runs ----------------
L = gen3_limits();
Lt = table();
for ii = 1:size(inp,1)
    if ~isfield(D.(inp{ii,1}), 'ideal'), continue; end
    r = D.(inp{ii,1}).ideal;
    [tg, qdg, qddg, taug] = grid1ms(r);
    dt = 1e-3;
    for j = 1:7
        Lt = [Lt; table(string(inp{ii,1}), j, L.size(j), max(abs(qdg(:,j))), L.v(j), 100*max(abs(qdg(:,j)))/L.v(j), ...
            dt*1e3*sum(abs(qdg(:,j)) > L.v(j)), max(abs(qddg(:,j))), L.a(j), 100*max(abs(qddg(:,j)))/L.a(j), ...
            dt*1e3*sum(abs(qddg(:,j)) > L.a(j)), max(abs(taug(:,j))), L.tau_rated(j), L.tau_peak(j), ...
            100*max(abs(taug(:,j)))/L.tau_peak(j), dt*1e3*sum(abs(taug(:,j)) > L.tau_rated(j)), ...
            dt*1e3*sum(abs(taug(:,j)) > L.tau_peak(j)), tg(end), ...
            'VariableNames', {'Input','joint','size','qd_max_rad_s','qd_limit','qd_pct','qd_over_ms', ...
            'qdd_max_rad_s2','qdd_limit','qdd_pct','qdd_over_ms','tau_max_Nm','tau_rated_Nm','tau_peak_Nm', ...
            'tau_pct_of_peak','tau_over_rated_ms','tau_over_peak_ms','t_end_s'})]; %#ok<AGROW>
    end
end
disp(Lt); writetable(Lt, fullfile(rd,'stage4_gen3limit_limits.csv'));

plots(D, W, inp, L, rd, opts.cases);

% ---------------- optional mass subset on the scaled input ----------------
P = [];
if opts.payload
    P = run_stage4_payload(struct('masses', [0.1 0.5 1.0], 'drives', {{'ideal','act246_jr','act246_fric'}}, ...
        'refs', false, 'outName', 'stage4_gen3limit_payload', ...
        'runOpts', struct('inputMat','input_gen3limit.mat','stopTime',st)));
end
G = struct('info', info, 'compare', T, 'dland', W, 'limits', Lt, 'payload', P);
end

% =====================================================================================
function [tg, qdg, qddg, taug] = grid1ms(r)
tg = (0:1e-3:r.t(end))';
[tu, iu] = unique(r.t, 'last');
qdg  = interp1(tu, r.qd(iu,:),  tg, 'linear');
taug = interp1(tu, r.tau(iu,:), tg, 'linear');
qddg = [diff(qdg); zeros(1,7)]/1e-3;   % forward difference on the 1 ms grid
end

function L = gen3_limits()   % same values as make_time_scaled_input.m
big = [1 1 1 1 0 0 0];
L.size = repmat("small", 7, 1); L.size(big == 1) = "large";
L.v = 1.36*big + 1.22*~big;
L.a = 5.2*big + 10*~big;
L.tau_rated = 39*big + 13*~big;
L.tau_peak  = 54*big + 34*~big;
end

function plots(D, W, inp, L, rd, cases)
% (1) landing difference to ideal, baseline vs scaled
fg = figure('Visible','off','Position',[50 50 1000 700]); tiledlayout(2,1);
act = W(W.Case ~= "ideal", :);
for pnl = 1:2
    nexttile;
    b = bar(categorical(strrep(act.Case,'_','\_')), [act.dLand_base_mm act.dLand_scaled_mm]); grid on;
    ylabel('\Delta landing vs ideal (mm)');
    legend(b, {'baseline (Gen3 limits exceeded)', sprintf('scaled k = %.2f', inp_k(inp))}, ...
        'Location','best');
    if pnl == 1, title('Landing difference to ideal torque, same case'); else, ylim([-20 20]); title('same, zoom \pm20 mm'); end
end
exportgraphics(fg, fullfile(rd,'stage4_gen3limit_dland.png'), 'Resolution',130); close(fg);

% (2) ideal runs: joint speed, acceleration, torque with Gen3 limit lines (joints 2, 4, 6)
fg = figure('Visible','off','Position',[50 50 1200 1000]); tiledlayout(3,2);
col = lines(7); J = [2 4 6];
for row = 1:3
    for ii = 1:size(inp,1)
        nexttile; hold on;
        if ~isfield(D.(inp{ii,1}),'ideal'), continue; end
        [tg, qdg, qddg, taug] = grid1ms(D.(inp{ii,1}).ideal);
        Y = {qdg, qddg, taug}; lim = {L.v, L.a, L.tau_peak};
        for jj = 1:3
            j = J(jj);
            plot(tg, Y{row}(:,j), 'Color', col(jj,:), 'DisplayName', sprintf('joint %d', j));
            yline([1 -1]*lim{row}(j), '--', 'Color', col(jj,:), 'HandleVisibility','off');
        end
        if row == 3
            for jj = 1:3, yline([1 -1]*L.tau_rated(J(jj)), ':', 'Color', col(jj,:), 'HandleVisibility','off'); end
        end
        grid on; xlim([0 tg(end)]);
        yl = {'joint speed (rad/s)','joint accel (rad/s^2)','applied torque (N m)'};
        ylabel(yl{row});
        if row == 1, title(sprintf('ideal torque, %s input (dashed: Gen3 limit)', inp{ii,1})); legend('Location','best'); end
        if row == 3, xlabel('time (s)'); title('dashed: peak 54 / 34 N m, dotted: rated 39 / 13 N m'); end
    end
end
exportgraphics(fg, fullfile(rd,'stage4_gen3limit_limits.png'), 'Resolution',130); close(fg);

% (3) ball flight, both inputs
fg = figure('Visible','off','Position',[50 50 1000 500]); hold on;
ls = {'-','--'}; col = lines(numel(cases));
for ii = 1:size(inp,1)
    for ic = 1:numel(cases)
        if ~isfield(D.(inp{ii,1}), cases{ic}), continue; end
        r = D.(inp{ii,1}).(cases{ic});
        s = linspace(0, r.flight, 100)';
        P = r.rel.p(:)' + s*r.rel.v(:)' + 0.5*s.^2*[0 0 -9.81];
        plot(P(:,1), P(:,3), ls{ii}, 'Color', col(ic,:), 'DisplayName', sprintf('%s %s', inp{ii,1}, strrep(cases{ic},'_','\_')));
        plot(r.land(1), 0, 'o', 'Color', col(ic,:), 'HandleVisibility','off');
    end
end
grid on; xlabel('x (m)'); ylabel('z (m)'); legend('Location','eastoutside');
title('Ball flight after release: baseline (solid) vs time-scaled (dashed)');
exportgraphics(fg, fullfile(rd,'stage4_gen3limit_flight.png'), 'Resolution',130); close(fg);
end

function k = inp_k(inp)
S = load(fullfile(fileparts(mfilename('fullpath')), inp{2,2}), 'time_scale_k'); k = S.time_scale_k;
end
