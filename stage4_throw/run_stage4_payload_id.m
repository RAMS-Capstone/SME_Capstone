function T = run_stage4_payload_id(opts)
% RUN_STAGE4_PAYLOAD_ID  Ball-mass change: identify the ball from the wind-up, then throw with it.
%   (2026-12-18, professor's first-meeting goal: keep the control performance when the end-effector
%   mass changes. Python prediction of the same steps: predict_payload_id.py)
%
%   For each real ball mass m and drive (run_stage4_throw cases 'ideal', 'act246_jr'):
%     known       the CTC knows m                                   (reference)
%     unknown     the CTC still assumes the nominal 0.1 kg          -> dLand_unknown_mm
%     plain / diff the CTC uses m_hat identified from run "unknown"  -> dLand_plain_mm / dLand_diff_mm
%                  (negative m_hat is clipped to 0 for the CTC)
%   Identification (offline, from the "unknown" run, wind-up t = 0.05 .. 1.45 s, before the throw at 1.5 s):
%     tau_meas(t) = tau_arm(q, qd, qdd) + m * phi(q, qd, qdd)
%       tau_arm : inverseDynamics(robotToTest)  (arm without the ball)
%       phi     : inverseDynamics(robotToTest + 1 kg ball) - tau_arm  (ball part, linear in m; inertia 1.6e-4*m)
%       q, qd   : logged, resampled to 1 ms; qdd = gradient of qd
%       tau_meas: logged joint torque (tau_applied; for joints 2, 4, 6 the gear output torque). Gen3 has a
%                 torque sensor in every joint; the motor current would need the rotor and friction terms.
%     least squares over all 7 joints and all samples -> m_hat
%   Two estimators:
%       plain : m fitted directly to tau_meas - tau_arm
%       diff  : the same motion with an EMPTY hand first (per drive, ball 1 mg, CTC knows it); its residual
%               tau_meas - tau_arm is subtracted first, so arm-model errors common to both runs cancel
%               (first MATLAB run 12-18: plain was ~20 % off for the 0.05 kg ball, the arm model in the CTC
%               is not exactly the Simscape plant)
%   Torque-sensor gain error (ideal drive only): tau_meas_j = g_j * tau_j, g_j = 1 +- 5 % per joint,
%     10 random draws (rng(1)); for each estimator the smallest and largest m_hat are thrown again.
%   Landing differences are to the "known" run of the same drive and ball (+ = farther).
%   opts: masses (default [0.05 0.2 0.5 1.0]; 0.1 kg is the nominal ball, nothing to identify),
%         drives (default {'ideal','act246_jr'}), gainDraws (10), outName ('stage4_payload_id')
%   Output (results/): stage4_payload_id_compare.csv, stage4_payload_id.png
%   Pass (per row): diff m_hat within 2 % of m and |dLand_diff| < 1 mm.
if nargin < 1, opts = struct(); end
d = struct('masses', [0.05 0.2 0.5 1.0], 'drives', {{'ideal','act246_jr'}}, 'gainDraws', 10, ...
           'outName', 'stage4_payload_id');
fn = fieldnames(d);
for k = 1:numel(fn), if ~isfield(opts,fn{k}), opts.(fn{k}) = d.(fn{k}); end, end
here = fileparts(mfilename('fullpath')); rd = fullfile(here,'results');
addpath(here); addpath(fullfile(here,'..','stage3_robot'));
M_NOM = 0.1; I_PER_KG = 1.6e-4;
rng(1); G = 1 + (2*rand(opts.gainDraws, 7) - 1)*0.05;

rows = {};
for drv = opts.drives
    tag = drv{1};
    fprintf('\n===== %s, empty hand (tare) =====\n', tag);
    tare = run1(tag, 1e-6, 1e-6);                   % empty hand (1 mg: Simscape needs a mass), CTC knows it
    for m = opts.masses
        fprintf('\n===== %s, ball %.3g kg =====\n', tag, m);
        C = run1(tag, m, m);
        A = run1(tag, m, M_NOM);
        mp = identify(A, ones(1,7), []);
        md = identify(A, ones(1,7), tare);
        fprintf('>>> %s %.3g kg: m_hat plain %.5f kg, m_hat diff %.5f kg\n', tag, m, mp, md);
        B  = run1(tag, m, max(mp, 0));
        Bd = run1(tag, m, max(md, 0));
        dl = @(r) 1e3*(r.land(1) - C.land(1));
        r = struct('drive', string(tag), 'ball_kg', m, 'land_x_known_m', C.land(1), ...
                   'dLand_unknown_mm', dl(A), 'rel_angle_unknown_deg', A.rel.angle, ...
                   'm_hat_plain_kg', mp, 'dLand_plain_mm', dl(B), ...
                   'm_hat_diff_kg', md, 'm_hat_diff_err_pct', 100*(md/m - 1), 'dLand_diff_mm', dl(Bd), ...
                   'gain_plain_m_hat_min_kg', NaN, 'gain_plain_m_hat_max_kg', NaN, 'gain_plain_dLand_worst_mm', NaN, ...
                   'gain_diff_m_hat_min_kg', NaN, 'gain_diff_m_hat_max_kg', NaN, 'gain_diff_dLand_worst_mm', NaN);
        if strcmp(tag, 'ideal')
            for nm = {'plain','diff'}
                tr = []; if strcmp(nm{1},'diff'), tr = tare; end
                e = arrayfun(@(i) identify(A, G(i,:), tr), 1:size(G,1));
                w = [min(e) max(e)];
                dw = arrayfun(@(x) dl(run1(tag, m, max(x, 0))), w);
                [~, iw] = max(abs(dw));
                r.(['gain_' nm{1} '_m_hat_min_kg']) = w(1); r.(['gain_' nm{1} '_m_hat_max_kg']) = w(2);
                r.(['gain_' nm{1} '_dLand_worst_mm']) = dw(iw);
            end
        end
        r.pass = abs(r.m_hat_diff_err_pct) < 2 && abs(r.dLand_diff_mm) < 1;
        fprintf('%s %.3g kg: unknown %+.1f mm | plain m_hat %.4f -> %+.2f mm | diff m_hat %.4f (%+.2f %%) -> %+.3f mm | gain +-5%%: plain worst %+.1f, diff worst %+.2f mm  %s\n', ...
            tag, m, r.dLand_unknown_mm, mp, r.dLand_plain_mm, md, r.m_hat_diff_err_pct, r.dLand_diff_mm, ...
            r.gain_plain_dLand_worst_mm, r.gain_diff_dLand_worst_mm, ternary(r.pass,'PASS','FAIL'));
        rows{end+1} = r; %#ok<AGROW>
    end
end
T = struct2table([rows{:}]);
disp(T);
writetable(T, fullfile(rd, [opts.outName '_compare.csv']));
for f = {'_compare.csv','.png'}
    p = fullfile(rd, ['tmp_payload_id_run' f{1}]); if isfile(p), delete(p); end
end

fg = figure('Visible','off','Position',[50 50 900 420]); hold on;
cl = lines(numel(opts.drives));
for i = 1:numel(opts.drives)
    k = T.drive == opts.drives{i};
    plot(T.ball_kg(k), abs(T.dLand_unknown_mm(k)), '-o', 'Color', cl(i,:));
    plot(T.ball_kg(k), max(abs(T.dLand_diff_mm(k)), 1e-4), '--s', 'Color', cl(i,:));
end
set(gca,'YScale','log'); grid on; xlabel('real ball mass (kg)'); ylabel('|landing difference| to CTC knowing the ball (mm)');
lg = [strcat(opts.drives, ': CTC assumes 0.1 kg'); strcat(opts.drives, ': CTC uses identified mass (empty-hand diff)')];
legend(strrep(lg(:),'_','\_'), 'Location','southeast');
title('Ball mass identified from the wind-up (0.05-1.45 s), then thrown');
exportgraphics(fg, fullfile(rd, [opts.outName '.png']), 'Resolution', 130); close(fg);
fprintf('%d / %d rows PASS. Results in %s\n', sum(T.pass), height(T), rd);

    function rc = run1(caseTag, mReal, mCtc)
        % nested: every name here must differ from the parent's variables (they would be shared)
        oc = struct('cases', {{caseTag}}, 'ballMass', mReal, 'ballInertia', I_PER_KG*mReal, ...
                    'ctcPayloadMass', mCtc, 'ctcPayloadInertia', I_PER_KG*mCtc, 'stopTime', 3.5, ...
                    'convergence', false, 'limitsAsRecord', true, 'outName', 'tmp_payload_id_run');
        Rc = run_stage4_throw(oc);
        rc = Rc.cases(1);
    end
end

function mh = identify(r, gain, tare)
% plain: fit tau_meas - tau_arm = m*phi.
% diff (tare given): subtract the empty-hand run's residual tau_meas_tare - tau_arm_model(tare) on the same
%   time grid first. What the arm model gets wrong (joint damping, link-parameter errors, sensor gain x arm
%   torque) is nearly the same in both runs of the same motion and cancels; a gain error then only scales
%   the ball part (error ~ eps * m instead of eps * arm torque).
[A, B, Y] = regressors(r);
res = Y .* gain - A;
if ~isempty(tare)
    [At, ~, Yt] = regressors(tare);
    res = res - (Yt .* gain - At);
end
mh = sum(B .* res, 'all') / sum(B .* B, 'all');
end

function [A, B, Y] = regressors(r)
% tau_arm, phi (unit ball) and the logged joint torque on a 1 ms grid of the wind-up
rb = r.robot; rb.DataFormat = 'column';
assert(norm(rb.Gravity) > 9, 'robotToTest has no gravity set');
one = make_payload_robot(rb, 1.0, 1.6e-4); one.DataFormat = 'column';
tg = (0.05:1e-3:1.45)';
[tu, iu] = unique(r.t);
q  = interp1(tu, r.q(iu,:),   tg, 'linear');
qd = interp1(tu, r.qd(iu,:),  tg, 'linear');
Y  = interp1(tu, r.tau(iu,:), tg, 'linear');
tw = (0.04:1e-3:1.46)';                                % one sample more each side for the derivative
qdw = interp1(tu, r.qd(iu,:), tw, 'linear');
qddw = gradient(qdw.', 1e-3).';
qdd = qddw(2:end-1,:);
n = numel(tg); A = zeros(n,7); B = zeros(n,7);
for i = 1:n
    A(i,:) = inverseDynamics(rb,  q(i,:).', qd(i,:).', qdd(i,:).').';
    B(i,:) = inverseDynamics(one, q(i,:).', qd(i,:).', qdd(i,:).').' - A(i,:);
end
end

function s = ternary(c,a,b), if c, s = a; else, s = b; end, end
