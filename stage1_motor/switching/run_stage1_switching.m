function T = run_stage1_switching
% RUN_STAGE1_SWITCHING  Switching MOSFET inverter vs average-value inverter, joint-2 motor.
%   Builds J2_PMSM_Switching.slx if missing (build_stage1_switching), runs the 20 cases of
%   predict_switching.py and compares with its CSV.
%   Cases (each at wm = 0 and 269 rad/s, iq_cmd = 3 and 7.14 A, 24 ms, last 12 ms averaged):
%     avg      average-value inverter (stages 1-4)
%     avg_dt   average-value + average dead-time error (0.5 us)
%     sw       switching, ideal MOSFETs
%     sw_dt    switching + 0.5 us dead time
%     sw_dt_r  switching + dead time + Rds 10 mOhm + 50 ns switching-loss estimate
%   Outputs (results/): stage1_switching_compare.csv, stage1_switching.png
%   Pass: iq ripple within 5 % (or 0.02 A), mean-torque difference within 0.1 %-point,
%         inverter loss within 3 % (or 0.02 W) of Python. About 1 minute per case.
here = fileparts(mfilename('fullpath'));
addpath(here); addpath(fullfile(here,'..'));
m = 'J2_PMSM_Switching';
if ~isfile(fullfile(here,[m '.slx'])), build_stage1_switching; end
load_system(fullfile(here,[m '.slx']));
inv0 = get_param(m,'ModelWorkspace').getVariable('inv');
py = readtable(fullfile(here,'results','predict_switching.csv'),'TextType','string');

C = { 'avg',    1, 0,      0,     0;
      'avg_dt', 1, 0.5e-6, 0,     0;
      'sw',     2, 0,      0,     0;
      'sw_dt',  2, 0.5e-6, 0,     0;
      'sw_dt_r',2, 0.5e-6, 10e-3, 50e-9 };
rows = {}; keep = struct();
for wm = [0 269]
    for iqc = [3 7.14]
        base = NaN;
        for k = 1:size(C,1)
            [name, mode, tdead, Rds, tsw] = C{k,:};
            inv = inv0; inv.mode = mode; inv.t_dead = tdead; inv.Rds = Rds; inv.tsw = tsw;
            inv.wm = wm; inv.iq_cmd = iqc;
            in = Simulink.SimulationInput(m);
            in = in.setVariable('inv', inv, 'Workspace', m);
            in = in.setModelParameter('StopTime','24e-3');
            tic; o = sim(in); rt = toc;
            t = o.sw_log.Time; d = o.sw_log.Data;
            sel = t > 12e-3;
            iq = d(sel,2); Te = d(sel,3); pl = d(sel,4);
            r = struct('inverter',string(name),'wm_rad_s',wm,'iq_cmd_A',iqc, ...
                'iq_mean_A',mean(iq),'iq_ripple_pp_A',max(iq)-min(iq), ...
                'Te_mean_Nm',mean(Te),'Te_ripple_pp_Nm',max(Te)-min(Te),'Te_mean_diff_pct',NaN, ...
                'P_inv_loss_W',mean(pl),'P_mech_W',mean(Te)*wm,'runtime_s',rt);
            if k == 1, base = r.Te_mean_Nm; end
            r.Te_mean_diff_pct = 100*(r.Te_mean_Nm/base - 1);
            % Python row
            q = py(py.inverter == name & abs(py.wm_rad_s - wm) < 1e-9 & abs(py.iq_cmd_A - iqc) < 1e-9, :);
            assert(height(q) == 1, 'no Python row for %s %g %g', name, wm, iqc);
            r.py_iq_ripple_pp_A = q.iq_ripple_pp_A; r.py_Te_mean_diff_pct = q.Te_mean_diff_pct;
            r.py_P_inv_loss_W = q.P_inv_loss_W;
            r.pass = abs(r.iq_ripple_pp_A - q.iq_ripple_pp_A) <= max(0.05*q.iq_ripple_pp_A, 0.02) && ...
                     abs(r.Te_mean_diff_pct - q.Te_mean_diff_pct) <= 0.1 && ...
                     abs(r.P_inv_loss_W - q.P_inv_loss_W) <= max(0.03*q.P_inv_loss_W, 0.02);
            rows{end+1} = r; %#ok<AGROW>
            fprintf('%-8s wm %5.1f iq %4.2f: iq pp %.3f A (py %.3f), dTe %+.3f %% (py %+.3f), loss %.3f W (py %.3f) %s  [%.0f s]\n', ...
                name, wm, iqc, r.iq_ripple_pp_A, q.iq_ripple_pp_A, r.Te_mean_diff_pct, q.Te_mean_diff_pct, ...
                r.P_inv_loss_W, q.P_inv_loss_W, ternary(r.pass,'PASS','FAIL'), rt);
            if wm == 269 && iqc == 7.14, keep.(name) = [t d]; end
        end
    end
end
T = struct2table([rows{:}]);
outDir = fullfile(here,'results'); if ~isfolder(outDir), mkdir(outDir); end
writetable(T, fullfile(outDir,'stage1_switching_compare.csv'));

f = figure('Visible','off','Position',[50 50 1000 650]); tiledlayout(2,1);
st = {'sw_dt',[0.85 0.45 0.1],'-',1; 'avg_dt',[0.1 0.4 0.8],'-',1; 'avg',[0 0 0],'--',1.6};
for col = [2 3]
    nexttile; hold on;
    for k = 1:size(st,1)
        x = keep.(st{k,1}); w = x(:,1) > 20e-3 & x(:,1) < 20.4e-3;
        plot(1e3*x(w,1), x(w,col+1), 'Color',st{k,2}, 'LineStyle',st{k,3}, 'LineWidth',st{k,4});
    end
    grid on; legend(st(:,1),'Location','northeast','Interpreter','none');
    if col == 2, ylabel('iq (A)'); title('J2 motor, iq_{cmd} 7.14 A, 269 rad/s, 25 kHz: switching (dead time 0.5 us) vs average-value');
    else, ylabel('T_e (N m)'); xlabel('time (ms)'); end
end
exportgraphics(f, fullfile(outDir,'stage1_switching.png'),'Resolution',130); close(f);
close_system(m,0);
fprintf('%d / %d cases match Python. Results in %s\n', sum(T.pass), height(T), outDir);
end

function s = ternary(c,a,b), if c, s = a; else, s = b; end, end
