function T = check_stage3_coupling(resultsDir)
% CHECK_STAGE3_COUPLING  (2026-12-18, 희수 + Claude Code, stage3 review S3-E1): does the error from a wrong rotor inertia in the CTC spread
% to the other joints through the mass matrix?
%
% Rigid model (gear stiff, current loop ideal). CTC: tau = Mc*a + h, a = qdd_r + Kp*e + Kd*ed.
%   nojr  : plant has the rotor (M + J), CTC does not (Mc = M)   -> (M+J) qdd = M a
%           e'' + Kd e' + Kp e = +(M+J)^-1 * J * a
%   jr_on : plant has no rotor (M), CTC assumes it (Mc = M + J)   ->  M qdd = (M+J) a
%           e'' + Kd e' + Kp e = -M^-1 * J * a
% J = diag(0, Jr, 0, 0, 0, 0, 0), Jr = 0.249. a is taken from the logged run.
% Two predictions per joint:
%   coupled  : full M(q) along the logged motion (robotPayload, the ball is held the whole run)
%   diagonal : joint 2 only, 1-DOF (forcing J a2/(M22+J) or -J a2/M22, other joints 0)
% Compared with the simulated error minus the ideal-torque error of the same reference (ctc_off).
% No new simulation: uses the saved runs of run_stage3_actuator (p2p_act_nojr_out.mat) and
% test_stage3_ctc_jr (p2p_ctc_jr_on_out.mat, p2p_ctc_off_out.mat = ideal reference).
%   resultsDir : folder with those three files (default: results/ next to this file)
%   Output (results/): stage3_coupling_check.csv, stage3_coupling_check.png
s3 = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(resultsDir), resultsDir = fullfile(s3,'results'); end
od = fullfile(s3,'results'); if ~exist(od,'dir'), mkdir(od); end
m = 'Gen3_J2_act';
ensure_stage3_model(m);
if ~bdIsLoaded(m), load_system(fullfile(s3,[m '.slx'])); end
mw = get_param(m,'ModelWorkspace');
rb = copy(mw.getVariable('robotPayload')); rb.DataFormat = 'column';
c = [m '/Computed Torque Controller'];
Kp = str2double(get_param([c '/Kp'],'Gain')); Kd = str2double(get_param([c '/Kd'],'Gain'));
jr = mw.getVariable('ctc_Jr'); Jr = jr(2);
close_system(m,0);
P = load(ensure_p2p_input());
tq = P.qdd_cmd.Time; Q = squeeze(P.qdd_cmd.Data); if size(Q,1)==7, Q = Q.'; end

I = load(fullfile(resultsDir,'p2p_ctc_off_out.mat'));
cases = {'nojr', 'p2p_act_nojr_out.mat', +1; 'jr_on', 'p2p_ctc_jr_on_out.mat', -1};
dt = 1e-3;
A = [0 1; -Kp -Kd]; Ad = expm(A*dt); Bd = A\((Ad - eye(2))*[0;1]);
Tall = table(); fig = figure('Visible','off','Position',[50 50 1300 1100]); tl = tiledlayout(7,2);
for ic = 1:size(cases,1)
    R = load(fullfile(resultsDir,cases{ic,2}));
    tg = (0:dt:min(R.t(end), I.t(end)))';
    g = @(S,f) interp1u(S.t, S.(f), tg);
    q = g(R,'q'); qd = g(R,'qd'); qr = g(R,'qr'); qdr = g(R,'qdr');
    qddr = interp1(tq, Q, tg, 'linear', 'extrap');
    e = qr - q; ed = qdr - qd;
    eI = g(I,'qr') - g(I,'q');
    esim = e - eI;
    a = qddr + Kp*e + Kd*ed;
    F = zeros(numel(tg),7); Fd = F;
    for k = 1:numel(tg)
        M = massMatrix(rb, q(k,:)');
        Jv = zeros(7,1); Jv(2) = Jr*a(k,2);
        if cases{ic,3} > 0
            MJ = M; MJ(2,2) = MJ(2,2) + Jr;
            F(k,:) = (MJ\Jv).';  Fd(k,2) = Jr*a(k,2)/MJ(2,2);
        else
            F(k,:) = -(M\Jv).';  Fd(k,2) = -Jr*a(k,2)/M(2,2);
        end
    end
    ep = lin(F, Ad, Bd); epd = lin(Fd, Ad, Bd);
    for j = 1:7
        rmsd = sqrt(mean((esim(:,j) - ep(:,j)).^2));
        cc = corrcoef(esim(:,j), ep(:,j)); if any(isnan(cc(:))), cc = [1 NaN; NaN 1]; end
        Tall = [Tall; table(string(cases{ic,1}), j, 1e3*max(abs(esim(:,j))), 1e3*max(abs(ep(:,j))), ...
            1e3*max(abs(epd(:,j))), 1e3*rmsd, 1e3*sqrt(mean(esim(:,j).^2)), cc(1,2), ...
            'VariableNames', {'Case','joint','sim_max_mrad','coupled_max_mrad','diag1dof_max_mrad', ...
            'rms_sim_minus_coupled_mrad','rms_sim_mrad','corr_sim_coupled'})]; %#ok<AGROW>
        nexttile(tl, (j-1)*2 + ic); hold on;
        plot(tg, 1e3*esim(:,j), 'k', 'LineWidth', 1.5); plot(tg, 1e3*ep(:,j), 'r--'); plot(tg, 1e3*epd(:,j), 'b:');
        grid on; ylabel(sprintf('e_%d (mrad)', j));
        if j == 1
            title(sprintf('%s: simulated (black) vs coupled prediction (red) vs joint-2 1-DOF (blue)', strrep(cases{ic,1},'_','\_')));
        end
        if j == 7, xlabel('time (s)'); end
    end
end
disp(Tall);
writetable(Tall, fullfile(od,'stage3_coupling_check.csv'));
exportgraphics(fig, fullfile(od,'stage3_coupling_check.png'), 'Resolution', 110); close(fig);
fprintf('Kp %g, Kd %g, Jr %g\n', Kp, Kd, Jr);
T = Tall;
end

function y = interp1u(t, v, tq)
[tu, iu] = unique(t, 'last'); y = interp1(tu, v(iu,:), tq, 'linear', 'extrap');
end

function E = lin(F, Ad, Bd)
E = zeros(size(F)); x = zeros(2, size(F,2));
for k = 1:size(F,1)
    E(k,:) = x(1,:);
    x = Ad*x + Bd*F(k,:);
end
end
