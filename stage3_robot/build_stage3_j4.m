function build_stage3_j4()
% BUILD_STAGE3_J4  Adds a joint-4 actuator next to the joint-2 one  ->  Gen3_J24_act.slx
%
%   Gen3_J2_act.slx (joint-2 actuator in its slot, payload CTC, ctc_Jr) is copied. Its slot
%   J2_Actuator_Slot is duplicated as J4_Actuator_Slot and put in series right after it:
%
%     CTC --tau_cmd(7)--> J2_Actuator_Slot --(7)--> J4_Actuator_Slot --tau_applied(7)--> Gen3
%                           joint 2 replaced          joint 4 replaced          ^ q(7), qd(7)
%
%   The copy is the same tested block (stage-2 J2_Actuator: torque->iq, FOC, dq PMSM, motor shaft,
%   harmonic-drive spring). Only these things change inside J4_Actuator_Slot:
%     - Selector / Assignment index 2 -> 4, inner subsystem renamed J4_Actuator
%     - parameter struct act.xxx -> act4.xxx (own struct: own start alignment theta_m0, omega_m0)
%     - log variable j2_act_log -> j4_act_log (same 10 columns)
%   Model workspace: act4 = j4_params() (= joint-2 hardware, docs/05) + Jr, aligned at q0;
%                    ctc_Jr = [0 Jr2 0 Jr4 0 0 0]' (the CTC knows both rotors).
%   Solver (ode23t, MaxStep 1e-3), compiled robotics blocks and the commented IK chain come with
%   the Gen3_J2_act copy. Gen3_J2_act.slx itself is not changed.
%
%   Run : build_stage3_j4  ->  run_stage3_j4
here = fileparts(mfilename('fullpath'));
src = 'Gen3_J2_act'; m = 'Gen3_J24_act';
ensure_stage3_model(src);
addpath(fullfile(here,'..','stage1_motor'));      % j4_params -> j2_params
for b = {src, m}, if bdIsLoaded(b{1}), close_system(b{1},0); end, end
load_system(fullfile(here,[src '.slx']));
save_system(src, fullfile(here,[m '.slx']));             % loaded copy is now Gen3_J24_act

s2 = [m '/J2_Actuator_Slot']; s4 = [m '/J4_Actuator_Slot']; J = 4;
assert(getSimulinkBlockHandle([s2 '/J2_Actuator']) > 0, 'J2_Actuator_Slot/J2_Actuator not found in %s', src);
p2 = get_param(s2,'Position'); dx = p2(3) - p2(1) + 60;
add_block(s2, s4, 'Position', p2 + [dx 0 dx 0]);

% ---- 1. inside the copy: joint index, names, parameters, log ----
for b = {'Select_tau','Select_q','Select_qd','Put_back_tau'}
    set_param([s4 '/' b{1}], 'Indices', num2str(J));
end
set_param([s4 '/J2_Actuator'], 'Name', 'J4_Actuator');
nAct = rename_struct(s4, 'act', 'act4');
lg = find_system(s4, 'LookUnderMasks','all', 'FollowLinks','on', 'BlockType','ToWorkspace');
nLog = 0;
for k = 1:numel(lg)
    if strcmp(get_param(lg{k},'VariableName'), 'j2_act_log')
        set_param(lg{k}, 'VariableName','j4_act_log', 'Name','log_j4_act'); nLog = nLog + 1;
    end
end
assert(nAct > 0 && nLog == 1, 'Copy of the joint-2 slot looks different than expected (%d act refs, %d logs)', nAct, nLog);
set_param(s4,'Description',sprintf(['Joint-%d actuator slot (copy of J2_Actuator_Slot by build_stage3_j4). ' ...
    'Selector takes joint %d, J4_Actuator (parameters act4) computes the applied torque, Assignment puts it back.'],J,J));
set_param([s4 '/J4_Actuator'],'Description',['Joint-4 actuator, same blocks as J2_Actuator ' ...
    '(stage 2: torque->iq, FOC, dq PMSM, motor shaft, harmonic-drive spring). Parameters: model workspace act4.']);
fprintf('J4_Actuator_Slot: %d parameter references act. -> act4., log j4_act_log\n', nAct);

% ---- 2. root wiring: J2 slot -> J4 slot -> robot (and the tau_applied log) ----
delete_line(m, 'J2_Actuator_Slot/1', 'Subsystem/1');
delete_line(m, 'J2_Actuator_Slot/1', 'To Workspace tau_applied/1');
L = { 'J2_Actuator_Slot/1','J4_Actuator_Slot/1'; 'Subsystem/1','J4_Actuator_Slot/2';
      'Subsystem/2','J4_Actuator_Slot/3'; 'J4_Actuator_Slot/1','Subsystem/1';
      'J4_Actuator_Slot/1','To Workspace tau_applied/1' };
for k = 1:size(L,1), add_line(m, L{k,1}, L{k,2}, 'autorouting','on'); end

% ---- 3. parameters: act4 aligned at q0, CTC knows both rotors ----
mw = get_param(m,'ModelWorkspace');
act = mw.getVariable('act');
act4 = j4_params();
act4.Jr = act4.N^2*(act4.Jm + act4.JWG);
act4.theta_m0 = 0; act4.omega_m0 = 0;
mw.assignin('act4', act4);
ctcJr = [0 act.Jr 0 act4.Jr 0 0 0]';
mw.assignin('ctc_Jr', ctcJr);
q0 = mw.getVariable('q0');
S0 = struct('q_cmd', q0(:), 'qd_cmd', zeros(7,1), 'qdd_cmd', zeros(7,1), 't_release_plan', 1e6);
[act,  tau0] = joint_actuator_init(m, S0, ctcJr, 2, 'act');
[act4, ~   ] = joint_actuator_init(m, S0, ctcJr, 4, 'act4');
mw.assignin('act', act); mw.assignin('act4', act4);
fprintf(['Start alignment at q0: q0(2) = %.4f, q0(4) = %.4f rad, tau0(2) = %.3f, tau0(4) = %.3f N m\n' ...
         '  theta_m0: joint 2 %.3f rad, joint 4 %.3f rad (motor side)\n'], ...
        q0(2), q0(4), tau0(2), tau0(4), act.theta_m0, act4.theta_m0);

set_param(m,'Description', ['Gen3 + stage-2 actuators on joints 2 and 4 (FOC, dq PMSM, rotor, elastic gear, ' ...
    'same hardware) + payload CTC with ctc_Jr = [0 Jr 0 Jr 0 0 0]. Built by build_stage3_j4.']);
save_system(m); close_system(m,0);
fprintf('Saved %s.slx (ctc_Jr(2) = %.3f, ctc_Jr(4) = %.3f kg m^2)\n', fullfile(here,m), ctcJr(2), ctcJr(4));
end

function n = rename_struct(sys, from, to)
% Every block parameter under sys that references from.xxx (whole word) -> to.xxx. Returns the count.
blks = find_system(sys, 'LookUnderMasks','all', 'FollowLinks','on', 'Type','Block');
pat = ['(?<![\w.])' from '\.'];
n = 0;
for k = 1:numel(blks)
    dp = get_param(blks{k}, 'DialogParameters');
    if ~isstruct(dp), continue; end
    f = fieldnames(dp);
    for i = 1:numel(f)
        try
            v = get_param(blks{k}, f{i});
        catch
            continue
        end
        if ~ischar(v), continue; end
        w = regexprep(v, pat, [to '.']);
        if strcmp(v, w), continue; end
        try
            set_param(blks{k}, f{i}, w); n = n + 1;
        catch err
            warning('Could not rename %s in %s: %s', f{i}, blks{k}, err.message);
        end
    end
end
end
