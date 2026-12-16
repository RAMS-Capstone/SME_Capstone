function build_stage4_digital(foc)
% BUILD_STAGE4_DIGITAL  Digital-controller copies of Gen3_J246_act (joints 2, 4, 6 actuators).
%
%   build_stage4_digital(false)  ->  stage3_robot/Gen3_J246_dctc.slx   digital CTC, continuous FOC
%   build_stage4_digital(true)   ->  stage3_robot/Gen3_J246_dig.slx    digital CTC and digital FOC
%   Gen3_J246_act.slx itself is not changed (built first by ensure_stage3_model if missing).
%
%   1  CTC (position loop), every dig.Ts_ctc = 1 ms   [A] usual 1 kHz robot joint loop
%        Subsystem/1 (q) -> ZOH Ts_ctc -> Quantizer dig.q_res -> CTC input q
%                           encoder angle = round(q / q_res) * q_res,  q_res = 2*pi / 2^dig.enc_bits
%        speed estimate  (q_enc[k] - q_enc[k-1]) / Ts_ctc  -> CTC input qd   (replaces Subsystem/2)
%                        dig.speed_from_encoder = 0 switches to the true speed sampled at Ts_ctc (case dig_ctc_vel)
%        CTC output -> Unit Delay (Ts_ctc, initial value dig.tau0) -> actuators and the tau_joint log
%                      = torque computed at sample k-1 is applied from k to k+1 (computation delay, ZOH)
%   2  FOC (only with foc = true), every act.Ts_i = 40 us   [A] EPOS4-class 25 kHz current loop
%        in each actuator (J2/J4/J6_Actuator/FOC_current_ctrl):
%        - the PI integrators xd, xq become Discrete-Time Integrators (forward Euler, period Ts_i);
%          the anti-windup path is unchanged
%        - vd, vq pass a Unit Delay (Ts_i) on the way to PMSM_dq_manual: the inverter applies the voltage
%          computed in the previous period as a constant for the whole period. That constant is the PWM
%          AVERAGE voltage over the period (switching ripple inside a period is not modelled)
%        Currents and shaft speed are read at the sample instants (the blocks before the Unit Delay /
%        integrators are evaluated there), so no extra ZOH is needed on the FOC inputs.
%   Encoder on the motor shaft (for wm) is not quantized: the FOC gets the exact sampled speed.
%
%   Model workspace: dig = struct(Ts_ctc, enc_bits, q_res, tau0 (7x1), q0q (7x1)); run_stage4_throw sets
%   tau0 (CTC output at t = 0) and q0q (quantized start angle) per run. act/act4/act6 get Ts_i if missing.
%   Solver: as Gen3_J246_act (ode23t, MaxStep 1e-3). With foc = true the solver must stop every 40 us,
%   so a run takes several times longer than the continuous model.
%
%   Python prediction of the same structure: stage4_throw/predict_digital.py
if nargin < 1, foc = false; end
here = fileparts(mfilename('fullpath'));
s3 = fullfile(here,'..','stage3_robot');
addpath(s3); addpath(fullfile(here,'..','stage1_motor'));
src = 'Gen3_J246_act';
if foc, m = 'Gen3_J246_dig'; else, m = 'Gen3_J246_dctc'; end
ensure_stage3_model(src);
for b = {src, m}, if bdIsLoaded(b{1}), close_system(b{1},0); end, end
load_system(fullfile(s3,[src '.slx']));
save_system(src, fullfile(s3,[m '.slx']));               % loaded copy is now m

mw = get_param(m,'ModelWorkspace');
q0 = mw.getVariable('q0'); q0 = q0(:);
dig = struct('Ts_ctc', 1e-3, 'enc_bits', 18, 'speed_from_encoder', 1);
dig.q_res = 2*pi/2^dig.enc_bits;
dig.q0q = round(q0/dig.q_res)*dig.q_res;
dig.tau0 = zeros(7,1);
mw.assignin('dig', dig);

% ---------------- 1. digital CTC ----------------
ctc = 'Computed Torque Controller';
lg = find_system(m, 'SearchDepth',1, 'BlockType','ToWorkspace', 'VariableName','tau_joint');
assert(numel(lg) == 1, 'tau_joint log not found at the root of %s', m);
lgName = get_param(lg{1},'Name');
delete_line(m, 'Subsystem/1', [ctc '/1']);
delete_line(m, 'Subsystem/2', [ctc '/2']);
delete_line(m, [ctc '/1'], 'J2_Actuator_Slot/1');
delete_line(m, [ctc '/1'], [lgName '/1']);
pc = get_param([m '/' ctc],'Position'); x0 = pc(1) - 260; y0 = pc(2) - 120;
B = @(lib, name, k, varargin) add_block(lib, [m '/' name], 'Position', [x0+70*k y0 x0+70*k+45 y0+30], varargin{:});
B('simulink/Discrete/Zero-Order Hold', 'Encoder_sample', 0, 'SampleTime','dig.Ts_ctc');
B('simulink/Discontinuities/Quantizer', 'Encoder_quantize', 1, 'QuantizationInterval','dig.q_res');
B('simulink/Discrete/Unit Delay', 'Encoder_prev', 2, 'InitialCondition','dig.q0q', 'SampleTime','dig.Ts_ctc');
B('simulink/Math Operations/Sum', 'Speed_diff', 3, 'Inputs','+-');
B('simulink/Math Operations/Gain', 'Speed_estimate', 4, 'Gain','1/dig.Ts_ctc');
B('simulink/Discrete/Zero-Order Hold', 'Speed_sample', 5, 'SampleTime','dig.Ts_ctc');
B('simulink/Sources/Constant', 'Speed_from_encoder', 6, 'Value','dig.speed_from_encoder');
B('simulink/Signal Routing/Switch', 'Speed_select', 7, 'Criteria','u2 ~= 0');
pc = get_param([m '/' ctc],'Position');
add_block('simulink/Discrete/Unit Delay', [m '/CTC_delay'], 'InitialCondition','dig.tau0', ...
    'SampleTime','dig.Ts_ctc', 'Position', [pc(3)+40 pc(2) pc(3)+85 pc(2)+30]);
L = { 'Subsystem/1','Encoder_sample/1'; 'Encoder_sample/1','Encoder_quantize/1';
      'Encoder_quantize/1',[ctc '/1']; 'Encoder_quantize/1','Encoder_prev/1';
      'Encoder_quantize/1','Speed_diff/1'; 'Encoder_prev/1','Speed_diff/2';
      'Speed_diff/1','Speed_estimate/1'; 'Speed_estimate/1','Speed_select/1';
      'Speed_from_encoder/1','Speed_select/2'; 'Subsystem/2','Speed_sample/1'; 'Speed_sample/1','Speed_select/3';
      'Speed_select/1',[ctc '/2'];
      [ctc '/1'],'CTC_delay/1'; 'CTC_delay/1','J2_Actuator_Slot/1'; 'CTC_delay/1',[lgName '/1'] };
for k = 1:size(L,1), add_line(m, L{k,1}, L{k,2}, 'autorouting','on'); end
set_param([m '/Encoder_quantize'],'Description','Joint encoder: angle quantized to dig.q_res = 2*pi/2^dig.enc_bits');
set_param([m '/CTC_delay'],'Description',['CTC torque computed at sample k-1 is applied from k to k+1 ' ...
    '(1 kHz, one-sample computation delay). Initial value dig.tau0 = CTC output at t = 0.']);
fprintf('Digital CTC: Ts %.0f us, %d-bit joint encoders (%.3g rad), speed by backward difference, 1-sample delay\n', ...
        1e6*dig.Ts_ctc, dig.enc_bits, dig.q_res);

% ---------------- 2. digital FOC ----------------
A = {'J2_Actuator_Slot/J2_Actuator','act'; 'J4_Actuator_Slot/J4_Actuator','act4'; 'J6_Actuator_Slot/J6_Actuator','act6'};
for i = 1:size(A,1)
    a = A{i,2};
    s = mw.getVariable(a);
    if ~isfield(s,'Ts_i'), s.Ts_i = 40e-6; mw.assignin(a, s); end
    if ~foc, continue; end
    act = [m '/' A{i,1}]; f = [act '/FOC_current_ctrl'];
    for ax = {'xd','xq'}
        blk = [f '/' ax{1}];
        assert(strcmp(get_param(blk,'BlockType'),'Integrator'), '%s is not an Integrator', blk);
        replace_block(f, 'Name', ax{1}, 'simulink/Discrete/Discrete-Time Integrator', 'noprompt');
        set_param(blk, 'IntegratorMethod','Integration: Forward Euler', 'gainval','1', ...
            'InitialCondition','0', 'SampleTime',[a '.Ts_i']);
    end
    pf = get_param(f,'Position');
    for k = 1:2
        nm = {'PWM_vd','PWM_vq'};
        add_block('simulink/Discrete/Unit Delay', [act '/' nm{k}], 'InitialCondition','0', ...
            'SampleTime',[a '.Ts_i'], 'Position', [pf(3)+30 pf(2)+40*(k-1) pf(3)+65 pf(2)+40*(k-1)+25]);
        delete_line(act, sprintf('FOC_current_ctrl/%d',k), sprintf('PMSM_dq_manual/%d',k));
        add_line(act, sprintf('FOC_current_ctrl/%d',k), [nm{k} '/1'], 'autorouting','on');
        add_line(act, [nm{k} '/1'], sprintf('PMSM_dq_manual/%d',k), 'autorouting','on');
        set_param([act '/' nm{k}],'Description',['Inverter: the voltage computed in the previous current-loop ' ...
            'period is applied as a constant (PWM average value) for the whole period.']);
    end
    fprintf('Digital FOC in %s: Ts_i %.0f us (%s.Ts_i), forward-Euler PI, PWM average voltage with 1-period delay\n', ...
            A{i,1}, 1e6*s.Ts_i, a);
end

if foc
    set_param(m,'Description',['Gen3_J246_act with a digital CTC (1 kHz, joint encoders, 1-sample delay) and ' ...
        'digital FOC (25 kHz, PWM average voltage). Built by build_stage4_digital(true).']);
else
    set_param(m,'Description',['Gen3_J246_act with a digital CTC (1 kHz, joint encoders, 1-sample delay); ' ...
        'FOC continuous. Built by build_stage4_digital(false).']);
end
save_system(m); close_system(m,0);
fprintf('Saved %s.slx\n', fullfile(s3,m));
end
