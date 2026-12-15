function replot_stage3_j4()
% REPLOT_STAGE3_J4  Redraws results/stage3_j4_compare.png from the saved runs, without simulating.
%   The 2026-12-12 figure had the bottom two panels (joint-4 iq, gear deflection) in colours that did
%   not match the legend. run_stage3_j4 now fixes one colour per case; this draws the same figure from
%   results/p2p_ctc_off_out.mat (ideal), p2p_act_jr_out.mat (joint 2 only, optional),
%   p2p_act24_jr_out.mat and p2p_act24_nojr4_out.mat, so no 20-30 min re-run is needed (about 10 s).
%   Colours: ideal blue (thick), act_jr orange dotted, act24_jr yellow, act24_nojr4 purple, in every panel.
here = fileparts(mfilename('fullpath'));
rd = fullfile(here,'results');
I = load(fullfile(rd,'p2p_ctc_off_out.mat'));
A2 = [];
if isfile(fullfile(rd,'p2p_act_jr_out.mat')), A2 = load(fullfile(rd,'p2p_act_jr_out.mat')); end
tags = {'act24_jr','act24_nojr4'};
C = cell(size(tags));
for k = 1:numel(tags)
    f = fullfile(rd,['p2p_' tags{k} '_out.mat']);
    assert(isfile(f), '%s not found: run run_stage3_j4 once on this PC', f);
    C{k} = load(f);
end
col = lines(7);         % ideal 1, act_jr 2, act24_jr 3, act24_nojr4 4
fg = figure('Visible','off','Position',[50 50 1100 1000]); tiledlayout(5,1);
eI = I.qr - I.q;
for jj = [2 4]
    nexttile; plot(I.t, 1e3*eI(:,jj), 'LineWidth',2, 'Color',col(1,:)); hold on;
    if ~isempty(A2), plot(A2.t, 1e3*(A2.qr(:,jj) - A2.q(:,jj)), ':', 'Color',col(2,:)); end
    for k = 1:numel(C), plot(C{k}.t, 1e3*(C{k}.qr(:,jj) - C{k}.q(:,jj)), 'Color',col(2+k,:)); end
    ylabel(sprintf('e_%d (mrad)', jj)); grid on;
    if jj == 2
        lg = {'ideal'}; if ~isempty(A2), lg{end+1} = 'act\_jr (J2 only)'; end
        legend([lg, strrep(tags,'_','\_')], 'Location','best');
        title('Actuators on joints 2 and 4, slow point-to-point: ideal torque vs actuators');
    end
end
nexttile; plot(I.t, I.tau(:,4), 'LineWidth',2, 'Color',col(1,:)); hold on;
for k = 1:numel(C), plot(C{k}.act4_t, C{k}.act4_log(:,9), 'Color',col(2+k,:)); end
ylabel('\tau_4 applied (N m)'); grid on;
nexttile; hold on;
for k = 1:numel(C), plot(C{k}.act4_t, C{k}.act4_log(:,2), 'Color',col(2+k,:)); end
ylabel('joint-4 i_q (A)'); grid on; legend(strrep(tags,'_','\_'), 'Location','best');
nexttile; hold on;
for k = 1:numel(C), plot(C{k}.act4_t, 1e3*C{k}.act4_log(:,10), 'Color',col(2+k,:)); end
ylabel('joint-4 gear deflection (mrad)'); xlabel('time (s)'); grid on;
legend(strrep(tags,'_','\_'), 'Location','best');
exportgraphics(fg, fullfile(rd,'stage3_j4_compare.png'), 'Resolution',130); close(fg);
fprintf('Saved %s\n', fullfile(rd,'stage3_j4_compare.png'));
end
