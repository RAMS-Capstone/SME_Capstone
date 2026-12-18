function build_stage1_switching
% BUILD_STAGE1_SWITCHING  Creates J2_PMSM_Switching.slx: the stage-1 joint-2 motor driven through
% a SWITCHING three-phase MOSFET inverter, next to the average-value inverter used in stages 1-4.
%
%   Same parts as stage 1, copied from J2_PMSM_Stage1.slx (no change to that model):
%     PMSM_dq_manual   : hand-built dq motor (unchanged)
%     FOC_current_ctrl : same PI + decoupling + voltage limit, but DIGITAL: integrators xd, xq
%                        become forward-Euler Discrete-Time Integrators with period inv.Ts (25 kHz),
%                        exactly as in stage4_throw/build_stage4_digital(true)
%   New parts (all in this file):
%     InvPark_advance : vd, vq -> va, vb, vc at the angle of the MIDDLE of the period in which the
%                       voltage will be applied (theta_e + 1.5*we*Ts: one period computation delay
%                       + half a period)
%     PWM_delay       : Unit Delay inv.Ts. The voltage computed at sample k is applied from k+1 to k+2
%     Inverter        : MATLAB Function, inv.mode selects
%                         1 = average-value inverter (what stages 1-4 use): the motor sees the commanded
%                             phase voltages as constants for the whole period; with inv.t_dead > 0 the
%                             usual average dead-time error  -sign(i)*Vdc*t_dead/Ts  is added per leg
%                         2 = switching inverter: 3 half-bridges (ideal MOSFET switches), centre-aligned
%                             triangle carrier, min-max (SVPWM-equivalent) zero-sequence injection,
%                             dead time t_dead after every gate edge (both switches off, the leg voltage
%                             is set by the current through the body diodes), on-resistance Rds on every
%                             leg. Wye motor: v_xn = v_leg,x - mean(v_leg)
%                       Inverter loss: conduction Rds*sum(i^2) + switching estimate
%                       2 transitions/leg/period * 0.5*Vdc*|i|*tsw   (only mode 2)
%     Park            : phase voltages -> vd, vq for PMSM_dq_manual (exact for this balanced machine)
%   Speed is imposed (wm constant, stage-1 test style): only the inverter differs between runs.
%   Fixed-step solver ode3, step inv.dt = 50 ns (800 steps per PWM period) so PWM edges are resolved.
%
%   Python prediction of the same structure: predict_switching.py (abc motor, independent code).
%   Run: run_stage1_switching  (builds this model when missing)
here = fileparts(mfilename('fullpath'));
s1 = fullfile(here,'..');
addpath(s1);
src = 'J2_PMSM_Stage1';
srcFile = fullfile(s1,'results',[src '.slx']);
if ~isfile(srcFile), srcFile = fullfile(s1,[src '.slx']); end
if ~isfile(srcFile)
    old = pwd; cd(s1); build_stage1_pmsm; cd(old); srcFile = fullfile(s1,[src '.slx']);
end
m = 'J2_PMSM_Switching';
p = j2_params();
inv = default_inv(p);
for b = {m, src}, if bdIsLoaded(b{1}), close_system(b{1},0); end, end
load_system('simulink');   % replace_block needs the library loaded (fresh MATLAB session)
load_system(srcFile);
new_system(m);
w = get_param(m,'ModelWorkspace'); w.assignin('p',p); w.assignin('inv',inv);
set_param(m,'SolverType','Fixed-step','Solver','ode3','FixedStep',num2str(inv.dt), ...
    'StopTime','24e-3','SignalLogging','off','SaveOutput','off','SaveTime','off');
set_param(m,'Description',['Stage 1 joint-2 motor: switching MOSFET inverter (inv.mode 2) vs average-value ' ...
    'inverter (inv.mode 1), same digital 25 kHz FOC. Built by build_stage1_switching.m']);

% ---------------- copied subsystems ----------------
add_block([src '/PMSM_dq_manual'],  [m '/PMSM_dq_manual']);
add_block([src '/FOC_current_ctrl'],[m '/FOC_current_ctrl']);
close_system(src,0);
f = [m '/FOC_current_ctrl'];
for ax = {'xd','xq'}
    b = [f '/' ax{1}];
    assert(strcmp(get_param(b,'BlockType'),'Integrator'), '%s is not an Integrator', b);
    replace_block(f, 'Name', ax{1}, 'simulink/Discrete/Discrete-Time Integrator', 'noprompt');
    set_param(b, 'IntegratorMethod','Integration: Forward Euler', 'gainval','1', ...
        'InitialCondition','0', 'SampleTime','inv.Ts');
end

% ---------------- sources, angle ----------------
A = @(lib,name,varargin) add_block(lib,[m '/' name],varargin{:});
A('simulink/Sources/Constant','iq_cmd','Value','inv.iq_cmd');
A('simulink/Sources/Constant','wm','Value','inv.wm');
A('simulink/Continuous/Integrator','theta_m','InitialCondition','0');
A('simulink/Math Operations/Gain','theta_e','Gain','p.pp');
A('simulink/Math Operations/Gain','advance','Gain','1.5*p.pp*inv.Ts');     % 1.5*we*Ts
A('simulink/Math Operations/Sum','theta_apply','Inputs','++');
A('simulink/Sources/Clock','Clock');

% ---------------- inverse Park (command, advanced angle) ----------------
ph = {'a','0'; 'b','-2*pi/3'; 'c','+2*pi/3'};
A('simulink/Signal Routing/Mux','vdq_theta','Inputs','3');
A('simulink/Signal Routing/Mux','vabc_cmd','Inputs','3');
for k = 1:3
    A('simulink/User-Defined Functions/Fcn',['v' ph{k,1} '_cmd'], ...
      'Expr',sprintf('u(1)*cos(u(3)+(%s)) - u(2)*sin(u(3)+(%s))',ph{k,2},ph{k,2}));
end
A('simulink/Discrete/Unit Delay','PWM_delay','InitialCondition','[0;0;0]','SampleTime','inv.Ts');

% ---------------- phase currents (for dead time and losses) ----------------
A('simulink/Signal Routing/Mux','idq_theta','Inputs','3');
A('simulink/Signal Routing/Mux','iabc','Inputs','3');
for k = 1:3
    A('simulink/User-Defined Functions/Fcn',['i' ph{k,1}], ...
      'Expr',sprintf('u(1)*cos(u(3)+(%s)) - u(2)*sin(u(3)+(%s))',ph{k,2},ph{k,2}));
end

% ---------------- inverter ----------------
A('simulink/User-Defined Functions/MATLAB Function','Inverter');
ch = find(sfroot,'-isa','Stateflow.EMChart','Path',[m '/Inverter']);
ch.Script = inverter_code();
dI = ch.find('-isa','Stateflow.Data','Name','inv');
if isempty(dI), dI = Stateflow.Data(ch); dI.Name = 'inv'; end
dI.Scope = 'Parameter';
A('simulink/Signal Routing/Demux','vn','Outputs','3');

% ---------------- Park -> motor ----------------
A('simulink/Signal Routing/Mux','vn_theta','Inputs','4');
A('simulink/User-Defined Functions/Fcn','park_d','Expr', ...
  '2/3*(u(1)*cos(u(4)) + u(2)*cos(u(4)-2*pi/3) + u(3)*cos(u(4)+2*pi/3))');
A('simulink/User-Defined Functions/Fcn','park_q','Expr', ...
  '-2/3*(u(1)*sin(u(4)) + u(2)*sin(u(4)-2*pi/3) + u(3)*sin(u(4)+2*pi/3))');

% ---------------- log ----------------
A('simulink/Signal Routing/Mux','log_mux','Inputs','7');
A('simulink/Sinks/To Workspace','sw_log','VariableName','sw_log','SaveFormat','Timeseries','Decimation','4');
A('simulink/Sinks/Terminator','diag_unused');

L = { 'wm/1','theta_m/1'; 'theta_m/1','theta_e/1'; 'wm/1','advance/1';
      'theta_e/1','theta_apply/1'; 'advance/1','theta_apply/2';
      'iq_cmd/1','FOC_current_ctrl/1'; 'PMSM_dq_manual/1','FOC_current_ctrl/2';
      'PMSM_dq_manual/2','FOC_current_ctrl/3'; 'wm/1','FOC_current_ctrl/4';
      'FOC_current_ctrl/3','diag_unused/1';
      'FOC_current_ctrl/1','vdq_theta/1'; 'FOC_current_ctrl/2','vdq_theta/2'; 'theta_apply/1','vdq_theta/3';
      'vdq_theta/1','va_cmd/1'; 'vdq_theta/1','vb_cmd/1'; 'vdq_theta/1','vc_cmd/1';
      'va_cmd/1','vabc_cmd/1'; 'vb_cmd/1','vabc_cmd/2'; 'vc_cmd/1','vabc_cmd/3';
      'vabc_cmd/1','PWM_delay/1';
      'PMSM_dq_manual/1','idq_theta/1'; 'PMSM_dq_manual/2','idq_theta/2'; 'theta_e/1','idq_theta/3';
      'idq_theta/1','ia/1'; 'idq_theta/1','ib/1'; 'idq_theta/1','ic/1';
      'ia/1','iabc/1'; 'ib/1','iabc/2'; 'ic/1','iabc/3';
      'PWM_delay/1','Inverter/1'; 'iabc/1','Inverter/2'; 'Clock/1','Inverter/3';
      'Inverter/1','vn/1';
      'vn/1','vn_theta/1'; 'vn/2','vn_theta/2'; 'vn/3','vn_theta/3'; 'theta_e/1','vn_theta/4';
      'vn_theta/1','park_d/1'; 'vn_theta/1','park_q/1';
      'park_d/1','PMSM_dq_manual/1'; 'park_q/1','PMSM_dq_manual/2'; 'wm/1','PMSM_dq_manual/3';
      'PMSM_dq_manual/1','log_mux/1'; 'PMSM_dq_manual/2','log_mux/2'; 'PMSM_dq_manual/3','log_mux/3';
      'Inverter/2','log_mux/4'; 'park_d/1','log_mux/5'; 'park_q/1','log_mux/6'; 'ia/1','log_mux/7';
      'log_mux/1','sw_log/1' };
for k = 1:size(L,1), add_line(m, L{k,1}, L{k,2}, 'autorouting','on'); end
% LOG_COLUMNS: 1 id 2 iq 3 Te 4 inverter loss (W) 5 vd applied 6 vq applied 7 ia
Simulink.BlockDiagram.arrangeSystem(m);
set_param(m,'SimulationCommand','update');
save_system(m, fullfile(here,[m '.slx'])); close_system(m,0);
fprintf('Saved %s\n', fullfile(here,[m '.slx']));
end

function inv = default_inv(p)
inv = struct();
inv.mode   = 1;          % 1 average-value, 2 switching
inv.Vdc    = p.Vdc;      % [A] 24 V
inv.Ts     = p.Ts_i;     % [A] 40 us = 25 kHz PWM and current loop (EPOS4 class)
inv.t_dead = 0;          % [A] 0.5 us in the dead-time cases (typical small-motor MOSFET drive, no maker data)
inv.Rds    = 0;          % [A] 10 mOhm in the loss case (low-voltage MOSFET class, no maker data)
inv.tsw    = 0;          % [A] 50 ns rise + fall in the loss case
inv.dt     = 50e-9;      % solver step, 800 per PWM period
inv.iq_cmd = 7.14;       % A  (joint-2 throw peak, stage 4)
inv.wm     = 269;        % rad/s motor (joint-2 throw peak 2.69 rad/s * 100)
end

function c = inverter_code()
c = strjoin({
'function [vn, ploss] = inverter(vabc, iabc, t, inv)'
'% Three-phase two-level MOSFET inverter feeding a wye motor. See build_stage1_switching.m.'
'%   vabc : commanded phase voltages for this period (V), iabc : phase currents (A), t : time (s)'
'Ts = inv.Ts; Vdc = inv.Vdc;'
'vabc = vabc(:); iabc = iabc(:);'
'vleg = zeros(3,1); ploss = 0;'
'if inv.mode == 1'
'    % average-value inverter (+ average dead-time error)'
'    vleg = vabc;'
'    if inv.t_dead > 0'
'        for x = 1:3'
'            if iabc(x) > 0, sg = 1; else, sg = -1; end'
'            vleg(x) = vleg(x) - sg*Vdc*inv.t_dead/Ts;'
'        end'
'    end'
'else'
'    % switching inverter: min-max injection, centre-aligned triangle carrier'
'    off = (max(vabc) + min(vabc))/2;'
'    d = min(1, max(0, 0.5 + (vabc - off)/Vdc));        % duty of the upper MOSFET'
'    tau = mod(t, Ts)/Ts;                               % position in the period, 0..1'
'    carrier = 2*abs(tau - 0.5);                        % 1 at period edges, 0 in the middle'
'    for x = 1:3'
'        on = d(x) > carrier;                           % upper switch gate'
'        if inv.t_dead > 0'
'            e1 = (tau - (0.5 - d(x)/2))*Ts;            % time since the rising gate edge'
'            e2 = (tau - (0.5 + d(x)/2))*Ts;            % time since the falling gate edge'
'            if (e1 >= 0 && e1 < inv.t_dead) || (e2 >= 0 && e2 < inv.t_dead)'
'                on = iabc(x) < 0;                      % both off: body diodes, i>0 -> lower, i<0 -> upper'
'            end'
'        end'
'        vleg(x) = Vdc*double(on) - inv.Rds*iabc(x);'
'    end'
'    ploss = inv.Rds*sum(iabc.^2) + sum(2*0.5*Vdc*abs(iabc)*inv.tsw/Ts);'
'end'
'vn = vleg - mean(vleg);'
'end'}, newline);
end
