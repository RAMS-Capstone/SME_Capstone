function T = run_stage4_fric_split(opts)
%RUN_STAGE4_FRIC_SPLIT  Split the uncompensated gear-friction case act246_fric by joint (2026-12-19).
%   Same throw, joints 2, 4, 6 actuators (Gen3_J246_act), CTC knows the ball and the rotor inertia, 24 V:
%     act246_jr      lossless
%     act246_fric    friction on joints 2, 4 (T0 2.9 Ncm) and 6 (T0 1.1 Ncm), eta 0.7, no compensation
%     act246_fric24  the same friction on joints 2 and 4 only (joint 6 actuator lossless)
%     act246_fric6   the same friction on joint 6 only (joints 2, 4 lossless)
%   for the ball masses of run_stage4_payload (0.05 0.1 0.2 0.5 1.0 kg), plus the ideal-torque reference.
%   Question: which joint's friction gives the -339 mm of act246_fric (0.1 kg), why |dLand| first falls
%   and then rises with the ball mass, and whether the two parts add up.
%   Limits are recorded, not errors (rule of the ball-mass study).
%   opts: masses (default [0.05 0.1 0.2 0.5 1.0]), outName ('stage4_fric_split')
%   Output (results/): <outName>_compare.csv, _dland.png, _limits.png, _landx.png (run_stage4_payload),
%                      <outName>_sum.png (parts vs total, joint-6 error at release)
if nargin < 1, opts = struct(); end
if ~isfield(opts,'masses'),  opts.masses = [0.05 0.1 0.2 0.5 1.0]; end
if ~isfield(opts,'outName'), opts.outName = 'stage4_fric_split'; end
here = fileparts(mfilename('fullpath')); rd = fullfile(here,'results');
T = run_stage4_payload(struct('masses', opts.masses, 'refs', false, 'outName', opts.outName, ...
    'drives', {{'ideal','act246_jr','act246_fric','act246_fric24','act246_fric6'}}));

M = T(T.Group == "main" & T.Status == "ok", :);
g = @(d) sortrows(M(M.Drive == d, :), 'ball_kg');
A = g("act_fric"); B = g("act_fric24"); C = g("act_fric6");
assert(isequal(A.ball_kg, B.ball_kg, C.ball_kg), 'friction split: missing runs');
S = table(A.ball_kg, A.dLand_mm, B.dLand_mm, C.dLand_mm, B.dLand_mm + C.dLand_mm, ...
    A.e6_rel_mrad, B.e6_rel_mrad, C.e6_rel_mrad, A.J2_tau_peak_Nm, B.J2_tau_peak_Nm, ...
    'VariableNames', {'ball_kg','dLand_all_mm','dLand_J24_mm','dLand_J6_mm','dLand_sum_mm', ...
    'e6_all_mrad','e6_J24_mrad','e6_J6_mrad','J2_tau_all_Nm','J2_tau_J24_Nm'});
S.sum_over_all = S.dLand_sum_mm ./ S.dLand_all_mm;
disp(S);
writetable(S, fullfile(rd, [opts.outName '_sum.csv']));

f = figure('Visible','off','Position',[50 50 1000 420]); tiledlayout(1,2);
nexttile; hold on;
plot(S.ball_kg, S.dLand_all_mm, '-o', 'DisplayName', 'friction J2+J4+J6 (act\_fric)');
plot(S.ball_kg, S.dLand_J24_mm, '-s', 'DisplayName', 'friction J2+J4 only');
plot(S.ball_kg, S.dLand_J6_mm,  '-^', 'DisplayName', 'friction J6 only');
plot(S.ball_kg, S.dLand_sum_mm, 'k--', 'DisplayName', 'J2+J4 only + J6 only');
grid on; set(gca,'XScale','log'); xlabel('ball mass (kg)'); ylabel('\Delta landing vs ideal (mm)');
legend('Location','best'); title('Uncompensated friction split by joint');
nexttile; hold on;
plot(S.ball_kg, S.e6_all_mrad, '-o', 'DisplayName', 'J2+J4+J6');
plot(S.ball_kg, S.e6_J24_mrad, '-s', 'DisplayName', 'J2+J4 only');
plot(S.ball_kg, S.e6_J6_mrad,  '-^', 'DisplayName', 'J6 only');
yline(0, 'k:', 'HandleVisibility','off');
grid on; set(gca,'XScale','log'); xlabel('ball mass (kg)'); ylabel('joint 6 error at release (mrad)');
legend('Location','best'); title('Joint 6 error at release');
exportgraphics(f, fullfile(rd, [opts.outName '_sum.png']), 'Resolution', 130); close(f);
end
