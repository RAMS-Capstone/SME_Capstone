function build_stage3_j6()
% BUILD_STAGE3_J6  Adds a joint-6 actuator after the joint-2 and joint-4 ones  ->  Gen3_J246_act.slx
%
%   Gen3_J24_act.slx is copied. Its slot J2_Actuator_Slot is duplicated once more as J6_Actuator_Slot
%   and put in series after J4_Actuator_Slot, the same way build_stage3_j4 made the joint-4 slot:
%
%     CTC --tau_cmd(7)--> J2 slot --(7)--> J4 slot --(7)--> J6 slot --tau_applied(7)--> Gen3
%
%   Same tested blocks (stage-2 J2_Actuator). Only these things change inside J6_Actuator_Slot:
%     - Selector / Assignment index 2 -> 6, inner subsystem renamed J6_Actuator
%     - parameter struct act.xxx -> act6.xxx,  log j2_act_log -> j6_act_log (same 10 columns)
%   Model workspace: act6 = j6_params() (maxon EC 32 flat 15 W + HD CSF-11-100, docs/07) + Jr, aligned at q0;
%                    ctc_Jr = [0 Jr2 0 Jr4 0 Jr6 0]' (the CTC knows all three rotors).
%   Joints 2 and 4 keep their act / act4 (unchanged). Gen3_J24_act.slx itself is not changed.
%
%   Run : build_stage3_j6  (or let ensure_stage3_model('Gen3_J246_act') build it), then
%         stage4_throw/run_stage4_throw with the act246_* cases
here = fileparts(mfilename('fullpath'));
src = 'Gen3_J24_act'; m = 'Gen3_J246_act';
ensure_stage3_model(src);
addpath(fullfile(here,'..','stage1_motor'));      % j6_params
for b = {src, m}, if bdIsLoaded(b{1}), close_system(b{1},0); end, end
load_system(fullfile(here,[src '.slx']));
save_system(src, fullfile(here,[m '.slx']));             % loaded copy is now Gen3_J246_act

s2 = [m '/J2_Actuator_Slot']; s4 = [m '/J4_Actuator_Slot']; s6 = [m '/J6_Actuator_Slot']; J = 6;
assert(getSimulinkBlockHandle([s4 '/J4_Actuator']) > 0, 'J4_Actuator_Slot not found in %s', src);
p4 = get_param(s4,'Position'); p2 = get_param(s2,'Position'); dx = p4(1) - p2(1);
add_block(s2, s6, 'Position', p4 + [dx 0 dx 0]);

% ---- 1. inside the copy: joint index, names, parameters, log ----
for b = {'Select_tau','Select_q','Select_qd','Put_back_tau'}
    set_param([s6 '/' b{1}], 'Indices', num2str(J));
end
set_param([s6 '/J2_Actuator'], 'Name', 'J6_Actuator');
nAct = rename_struct(s6, 'act', 'act6');
lg = find_system(s6, 'LookUnderMasks','all', 'FollowLinks','on', 'BlockType','ToWorkspace');
nLog = 0;
for k = 1:numel(lg)
    if strcmp(get_param(lg{k},'VariableName'), 'j2_act_log')
        set_param(lg{k}, 'VariableName','j6_act_log', 'Name','log_j6_act'); nLog = nLog + 1;
    end
end
assert(nAct > 0 && nLog == 1, 'Copy of the joint-2 slot looks different than expected (%d act refs, %d logs)', nAct, nLog);
set_param(s6,'Description',sprintf(['Joint-%d actuator slot (copy of J2_Actuator_Slot by build_stage3_j6). ' ...
    'Selector takes joint %d, J6_Actuator (parameters act6) computes the applied torque, Assignment puts it back.'],J,J));
set_param([s6 '/J6_Actuator'],'Description',['Joint-6 actuator, same blocks as J2_Actuator, small hardware ' ...
    '(maxon EC 32 flat 15 W + HD CSF-11-100). Parameters: model workspace act6.']);
fprintf('J6_Actuator_Slot: %d parameter references act. -> act6., log j6_act_log\n', nAct);

% ---- 2. root wiring: J4 slot -> J6 slot -> robot (and the tau_applied log) ----
delete_line(m, 'J4_Actuator_Slot/1', 'Subsystem/1');
delete_line(m, 'J4_Actuator_Slot/1', 'To Workspace tau_applied/1');
L = { 'J4_Actuator_Slot/1','J6_Actuator_Slot/1'; 'Subsystem/1','J6_Actuator_Slot/2';
      'Subsystem/2','J6_Actuator_Slot/3'; 'J6_Actuator_Slot/1','Subsystem/1';
      'J6_Actuator_Slot/1','To Workspace tau_applied/1' };
for k = 1:size(L,1), add_line(m, L{k,1}, L{k,2}, 'autorouting','on'); end

% ---- 3. parameters: act6 aligned at q0, CTC knows all three rotors ----
mw = get_param(m,'ModelWorkspace');
act = mw.getVariable('act'); act4 = mw.getVariable('act4');
act6 = j6_params();
act6.Jr = act6.N^2*(act6.Jm + act6.JWG);
act6.theta_m0 = 0; act6.omega_m0 = 0;
mw.assignin('act6', act6);
ctcJr = [0 act.Jr 0 act4.Jr 0 act6.Jr 0]';
mw.assignin('ctc_Jr', ctcJr);
q0 = mw.getVariable('q0');
S0 = struct('q_cmd', q0(:), 'qd_cmd', zeros(7,1), 'qdd_cmd', zeros(7,1), 't_release_plan', 1e6);
[act,  tau0] = joint_actuator_init(m, S0, ctcJr, 2, 'act');
[act4, ~   ] = joint_actuator_init(m, S0, ctcJr, 4, 'act4');
[act6, ~   ] = joint_actuator_init(m, S0, ctcJr, 6, 'act6');
mw.assignin('act', act); mw.assignin('act4', act4); mw.assignin('act6', act6);
fprintf(['Start alignment at q0: q0(6) = %.4f rad, tau0(6) = %.4f N m, theta_m0(6) = %.3f rad (motor side)\n' ...
         '  joint 6: Jr = %.4f kg m^2, Kg = %.3g N m/rad, Imax = %.2f A\n'], ...
        q0(6), tau0(6), act6.theta_m0, act6.Jr, act6.Kg, act6.Imax);

set_param(m,'Description', ['Gen3 + stage-2 actuators on joints 2, 4 (EC-i 52 + CSG-17-100) and 6 ' ...
    '(EC 32 flat + CSF-11-100) + payload CTC with ctc_Jr = [0 Jr2 0 Jr4 0 Jr6 0]. Built by build_stage3_j6.']);
save_system(m); close_system(m,0);
fprintf('Saved %s.slx (ctc_Jr(2) = %.3f, ctc_Jr(4) = %.3f, ctc_Jr(6) = %.4f kg m^2)\n', fullfile(here,m), ...
        ctcJr(2), ctcJr(4), ctcJr(6));
end
