function p = j2_params()
% J2_PARAMS  Joint-2 actuator parameters (stage 1: motor + current loop).
%   Source of every value: 관절2_기준사양_결정.md (2026-11-16)
%   Motor : maxon EC-i 52 180 W, 24 V winding #574741 (catalog, block commutation)
%   Gear  : Harmonic Drive CSG-17-100-2A-R-BB-LW (product page)
%   Drive : maxon EPOS4 50/15 class, 24 V bus (assumption)
%   [M] = manufacturer value, [C] = converted/calculated, [A] = modelling assumption

% ---------------- motor (dq, amplitude-invariant Park) ----------------
kM_B   = 0.0481;                      % [M] torque constant, block commutation, N*m/A
p.pp   = 8;                           % [M] pole pairs
p.Rs   = 0.0935/2;                    % [C] phase resistance = R(ph-ph)/2, wye [A], 25 C
p.Ld   = 0.123e-3/2;                  % [C] = L(ph-ph)/2, non-salient [A]
p.Lq   = p.Ld;
p.Kt   = pi/(2*sqrt(3))*kM_B;         % [C] sinusoidal torque const (phase-current amplitude); datasheet check 2026-12-02 (Heesoo): model speed const 189.7 vs 198 rpm/V (-4.2%, Vmax=Vdc/sqrt3), Kt*IN 0.455 vs 0.438 N*m (+3.9%); kept as assumption
p.psi  = p.Kt/(1.5*p.pp);             % [C] PM flux linkage, Wb
p.Jm   = 170e-7;                      % [M] rotor inertia, kg*m^2
p.IN   = 2/sqrt(3)*9.03;              % [C] continuous current, amplitude (10.43 A)
p.nmax_rpm = 6000;                    % [M]

% ---------------- drive ----------------
p.Vdc   = 24;                         % [A] Gen3 nominal supply (18 V for sensitivity case)
p.Vmax  = 0.9*p.Vdc/sqrt(3);          % [C] |v_dq| limit, EPOS4 max output 0.9*Vcc, SVPWM linear
p.Imax  = 20.9;                       % [A] current COMMAND limit, case A (2 x IN). Case B: 10.4
wc      = 2*pi*1000;                  % [A] current-loop bandwidth 1 kHz
p.Kp    = wc*p.Lq;                    % [C] V/A   (pole-zero cancellation design)
p.Ki    = wc*p.Rs;                    % [C] V/(A*s)
p.Kaw   = p.Ki/p.Kp;                  % [C] back-calculation anti-windup gain, 1/s
p.Ts_i  = 40e-6;                      % [A] digital current loop period (EPOS4 class 25 kHz), used only by the
                                      %     digital models (stage4_throw/build_stage4_digital); continuous otherwise

% ---------------- gear (used from stage 2) ----------------
p.N     = 100;                        % [M]
p.JWG   = 0.079e-4;                   % [M] wave-generator inertia (brochure, re-check)
p.s     = -1;                         % [M] CS fixed, FS output -> output opposes input
p.Kg    = 1.4e4;                      % [M] torsional stiffness K2, N*m/rad (K1 1.0e4, K3 1.6e4)
p.zeta_g= 0.05;                       % [A] gear-mode damping ratio (no maker data)
p.cg    = 2*p.zeta_g*sqrt(p.Kg*p.N^2*(p.Jm+p.JWG));   % [C] N*m*s/rad, joint side
p.tau_lim = 70;                       % [M] gear torque check in stage 4 (CSG-17-100 limit used since stage 3)
% gear friction at the motor shaft: tf = tanh(wm/fric_weps)*(fric_T0 + fric_mu*|tau_J|/N)  (stage 2 actuator)
%   off by default.  Friction cases (stage4_throw/run_stage4_throw.m): fric_T0 = 0.029 N*m [M] HD CSG-2A
%   catalogue Table 32.2, no-load starting torque size 17 i=100 = 2.9 Ncm (running torque at speed is higher,
%   graph only); fric_mu = 1/eta - 1 [A] eta = 0.7 (docs/02, 0.6-0.8): driving efficiency 1/(1+mu), back-driving 1-mu
p.fric_T0   = 0;                      % N*m, motor side
p.fric_mu   = 0;                      % -
p.fric_weps = 1;                      % [A] rad/s (motor), smooth sign
% the drive's friction feed-forward: iq_cmd += tanh(wm/fric_weps)*(ff_T0 + ff_mu*|tau_cmd|/N)/Kt  (off by default)
p.ff_T0     = 0;
p.ff_mu     = 0;

% ---------------- stage-1 test fixture ----------------
p.J_test = p.Jm + p.JWG + 0.5/p.N^2;  % [A] motor + WG + 0.5 kg*m^2 joint-side load
end
