function p = j6_params()
% J6_PARAMS  Joint-6 actuator parameters (stage 4, third throw joint). Decision 2026-12-16 (docs/07).
%   Same blocks as joints 2 and 4 (stage-2 J2_Actuator: torque->iq, FOC, dq PMSM, motor shaft, elastic gear),
%   a SMALL motor and gear because joint 6 needs little torque:
%     throw demand (MATLAB 1 ms trace, docs/05): peak 1.28 N m, RMS 0.47 N m, speed 1.98 rad/s,
%     link inertia M66 0.009-0.012 kg m^2  (the joint-2 actuator would give Jr/M66 > 20)
%   Motor : maxon EC 32 flat 15 W, 24 V winding (maxon catalogue page EN 21-292)
%   Gear  : Harmonic Drive CSF-11-100 (HD CSF/CSG catalogue: rating table, Table 36, Table 43). CSG has no size 11.
%   Drive : maxon EPOS4 class, 24 V bus, same as joints 2 and 4
%   [M] = manufacturer value, [C] = converted/calculated, [A] = modelling assumption

% ---------------- motor (dq, amplitude-invariant Park) ----------------
kM_B   = 0.049;                       % [M] torque constant, block commutation, N*m/A (24 V winding)
p.pp   = 4;                           % [M] pole pairs
p.Rs   = 13.8/2;                      % [C] phase resistance = R(ph-ph)/2 = 6.9 Ohm, wye [A]
p.Ld   = 7.72e-3/2;                   % [C] = L(ph-ph)/2 = 3.86 mH, non-salient [A]
p.Lq   = p.Ld;
p.Kt   = pi/(2*sqrt(3))*kM_B;         % [C] sinusoidal torque constant (phase-current amplitude), 0.0444 N*m/A
p.psi  = p.Kt/(1.5*p.pp);             % [C] PM flux linkage, Wb
p.Jm   = 35e-7;                       % [M] rotor inertia 35 g cm^2
p.IN   = 2/sqrt(3)*0.5;               % [C] nominal current 0.5 A (block) -> amplitude 0.577 A
p.nmax_rpm = 10000;                   % [M]

% ---------------- drive (same rules as j2_params) ----------------
p.Vdc   = 24;                         % [A]
p.Vmax  = 0.9*p.Vdc/sqrt(3);          % [C] 12.47 V
p.Imax  = 2*p.IN;                     % [A] current COMMAND limit 2 x IN = 1.15 A (case A rule of joint 2)
wc      = 2*pi*1000;                  % [A] current-loop bandwidth 1 kHz (same design as joint 2)
p.Kp    = wc*p.Lq;                    % [C] V/A
p.Ki    = wc*p.Rs;                    % [C] V/(A*s)
p.Kaw   = p.Ki/p.Kp;                  % [C] 1/s
p.Ts_i  = 40e-6;                      % [A] digital current loop period (EPOS4 class 25 kHz), digital models only

% ---------------- gear ----------------
p.N     = 100;                        % [M]
p.JWG   = 0.012e-4;                   % [M] wave-generator inertia, CSF-11
p.s     = -1;                         % [M] CS fixed, FS output -> output opposes input
p.Kg    = 0.27e4;                     % [M] torsional stiffness K1 (below T1 = 0.8 N m; RMS demand 0.47 N m).
                                      %     K2 = 0.34e4 above T1: K1 is the softer, conservative choice
p.zeta_g= 0.05;                       % [A] as joint 2
p.cg    = 2*p.zeta_g*sqrt(p.Kg*p.N^2*(p.Jm+p.JWG));
p.tau_lim = 11;                       % [M] limit for repeated peak torque, CSF-11-100 (N m)
% gear friction / feed-forward: off by default (CSF-11 no-load starting torque is 1.1 Ncm [M], Table 36)
p.fric_T0   = 0;
p.fric_mu   = 0;
p.fric_weps = 1;
p.ff_T0     = 0;
p.ff_mu     = 0;

% ---------------- stage-1 test fixture ----------------
p.J_test = p.Jm + p.JWG + 0.01/p.N^2; % [A] motor + WG + 0.01 kg*m^2 joint-side load (about M66)
end
