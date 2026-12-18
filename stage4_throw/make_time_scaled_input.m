function info = make_time_scaled_input(k, outName)
% MAKE_TIME_SCALED_INPUT  Play the baseline throw slower by a factor k, along the same hand path.
%   info = make_time_scaled_input()        k = smallest value (rounded up to 0.05) that keeps every joint
%                                          command inside the Kinova Gen3 speed and acceleration limits
%   info = make_time_scaled_input(k)       given k
%   info = make_time_scaled_input(k, name) output file name in stage4_throw/ (default 'input_gen3limit.mat')
%
%   Uniform time scaling of stage3_robot/baseline_input_decel.mat (0-4 s, throw 1.5-2.1 s):
%     t' = k t,  q'(t') = q(t'/k),  qd'(t') = qd(t'/k)/k,  qdd'(t') = qdd(t'/k)/k^2
%     t_release_plan' = k * 2.1,  t_throw_start_plan' = k * 1.5 (used by run_stage4_throw for the
%     throw window), 1 ms samples kept (the new input is k * 4 s long, the end rest is stretched too).
%   Values between the original 1 ms samples are linear interpolations (as From Workspace reads them).
%
%   Gen3 limits (희수 project hand-over document claude/종합설계_인수인계_1108.md section 7-1, taken from the
%   Kinova Gen3 User Guide r12.0 tables 9, 38-43, 70-71; the PDF is not in this repository):
%                         large (joints 1-4)   small (joints 5-7)
%     no-load max speed   1.36 rad/s (13 rpm)  2.62 rad/s (25 rpm)
%     joint speed limit   1.39 rad/s           1.22 rad/s
%     accel hard limit    5.2 rad/s^2          10 rad/s^2
%     rated / peak torque 39 / 54 N m          13 / 34 N m
%   Speed limit used = the smaller of the two rows (1.36 large, 1.22 small). Team docs 02/05 give 1.36 and
%   1.3963 rad/s for the large actuator; the smaller value (1.36) is used.
%
%   Also writes stage4_throw/results/stage4_gen3limit_input_limits.csv: per joint max |qd|, |qdd| of the
%   original and the scaled command and their percentage of the limits.
here = fileparts(mfilename('fullpath'));
s3 = fullfile(here,'..','stage3_robot');
if nargin < 2 || isempty(outName), outName = 'input_gen3limit.mat'; end
S = load(fullfile(s3,'baseline_input_decel.mat'));
L = gen3_limits();

t0 = S.q_cmd.Time(:);
q   = rows7(S.q_cmd.Data);
qd  = rows7(S.qd_cmd.Data);
qdd = rows7(S.qdd_cmd.Data);
vmax = max(abs(qd), [], 1);
amax = max(abs(qdd), [], 1);
kv = max(vmax ./ L.v);                 % qd scales with 1/k
ka = sqrt(max(amax ./ L.a));           % qdd scales with 1/k^2
kneed = max([kv ka 1]);
kmin = ceil(kneed/0.05 - 1e-9)*0.05;
if nargin < 1 || isempty(k), k = kmin; end

t1 = (0:1e-3:k*t0(end))';
if t1(end) < k*t0(end) - 1e-9, t1(end+1) = k*t0(end); end
ts = t1/k;                              % original time of every new sample
q1   = interp1(t0, q,   ts, 'linear');
qd1  = interp1(t0, qd,  ts, 'linear')/k;
qdd1 = interp1(t0, qdd, ts, 'linear')/k^2;

O = struct();
O.q_cmd   = timeseries(reshape(q1.',   7, 1, []), t1, 'Name', 'q_cmd');
O.qd_cmd  = timeseries(reshape(qd1.',  7, 1, []), t1, 'Name', 'qd_cmd');
O.qdd_cmd = timeseries(reshape(qdd1.', 7, 1, []), t1, 'Name', 'qdd_cmd');
O.t_release_plan = k*S.t_release_plan;
O.t_throw_start_plan = k*1.5;
O.time_scale_k = k;
O.time_scale_source = 'stage3_robot/baseline_input_decel.mat';
O.time_scale_note = sprintf(['uniform time scaling, k = %.2f (Gen3 limits need k >= %.4f: speed %.4f, ' ...
    'accel %.4f), made by make_time_scaled_input.m'], k, kneed, kv, ka);
save(fullfile(here, outName), '-struct', 'O');

% check what was written
v1 = max(abs(qd1), [], 1); a1 = max(abs(qdd1), [], 1);
Tl = table((1:7)', L.size, L.v(:), L.a(:), vmax(:), amax(:), v1(:), a1(:), ...
    100*v1(:)./L.v(:), 100*a1(:)./L.a(:), ...
    'VariableNames', {'joint','size','v_limit_rad_s','a_limit_rad_s2','orig_qd_max','orig_qdd_max', ...
    'scaled_qd_max','scaled_qdd_max','scaled_qd_pct','scaled_qdd_pct'});
Tl.k = repmat(k, 7, 1); Tl.k_needed = repmat(kneed, 7, 1);
rd = fullfile(here,'results'); if ~exist(rd,'dir'), mkdir(rd); end
writetable(Tl, fullfile(rd,'stage4_gen3limit_input_limits.csv'));
disp(Tl);
fprintf(['k needed %.4f (speed %.4f, accel %.4f) -> rounded up %.2f, used %.2f. ' ...
    'Release %.3f s, input %.3f s long, %d samples. Written %s\n'], kneed, kv, ka, kmin, k, ...
    O.t_release_plan, t1(end), numel(t1), outName);
info = struct('k', k, 'k_needed', kneed, 'k_speed', kv, 'k_accel', ka, 'k_rounded', kmin, ...
    'table', Tl, 'file', fullfile(here, outName));
end

function L = gen3_limits()
big = [1 1 1 1 0 0 0];
L.size = repmat("small", 7, 1); L.size(big == 1) = "large";
L.v = 1.36*big + 1.22*~big;            % min(no-load speed, joint speed limit)
L.a = 5.2*big + 10*~big;
L.tau_rated = 39*big + 13*~big;
L.tau_peak  = 54*big + 34*~big;
end

function Y = rows7(D)
D = squeeze(D);
if size(D,1) == 7 && size(D,2) ~= 7, Y = D.'; else, Y = D; end
end
