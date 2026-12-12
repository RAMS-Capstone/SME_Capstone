function [act, tau0] = joint_actuator_init(model, S, ctcJr, J, actName)
% JOINT_ACTUATOR_INIT  Start the actuator of joint J in equilibrium with the robot.
%   Same as j2_actuator_init, for any joint and any parameter struct name in the model workspace:
%       theta_m0 = s*N*(q0(J) + tau0(J)/Kg),   omega_m0 = s*N*dq0(J)   ->   tau_J(0) = tau0(J)
%   tau0 = CTC output at t = 0 (payload robot while the ball is held), computed by j2_actuator_init.
%
%   model   : loaded model with q0, dq0, robotPayload, robotToTest, the CTC Kp/Kd blocks and actName
%   S       : input struct (q_cmd, qd_cmd, qdd_cmd, t_release_plan), e.g. load('p2p_input.mat')
%   ctcJr   : 7x1 reflected inertia the CTC uses in this run ([] = model value of ctc_Jr)
%   J       : joint index (2, 4, ...)
%   actName : model-workspace variable of that actuator ('act' for joint 2, 'act4' for joint 4)
if nargin < 3, ctcJr = []; end
[~, tau0] = j2_actuator_init(model, S, ctcJr);          % tau0 does not depend on the act struct
mw = get_param(model,'ModelWorkspace');
act = mw.getVariable(actName);
q0 = mw.getVariable('q0'); q0 = q0(:);
dq0 = mw.getVariable('dq0'); dq0 = dq0(:);
act.theta_m0 = act.s*act.N*(q0(J) + tau0(J)/act.Kg);
act.omega_m0 = act.s*act.N*dq0(J);
end
