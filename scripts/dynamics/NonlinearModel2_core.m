function XDOT = NonlinearModel2_core(X, T, P)
% Quadcopter 6DoF bodyframe with Euler angle ZYX.
% Terms:
%  - States X = [u v w p q r phi theta psi]'
%  - Inputs T = [T1 T2 T3 T4]' (Thrust in Newtons units)
%  - Thrust pushes in +Z_body
%  - Gravity force [0 0 -g] in inertial frame (Z_inertial acting upwards)
%  - P stores: m, J (3x3), r1..r4 (relative to CoM), kM, spins(4x1), g

% ----- unpack states -----
u = X(1);  v = X(2);  w = X(3);
p = X(4);  q = X(5);  r = X(6);
phi = X(7); theta = X(8); psi = X(9);

% ----- Inputs (Thrust by motors, N) -----
T1 = T(1); T2 = T(2); T3 = T(3); T4 = T(4);
Tvec = [T1;T2;T3;T4];
Ttot = sum(Tvec);            % Total thrust [N]

% ----- Parameters -----
m  = P.m;                    % mass [kg]
J  = P.J;                    % Inertia matrix 3x3 [kg·m^2]
g  = P.g;                    % Gravity [m/s^2]
r1 = P.r1; r2 = P.r2; r3 = P.r3; r4 = P.r4;   % Position of r relative to CoM [m]
kM = P.kM;                                  % [N·m/N]
sgn = P.spins(:).';                         % 1x4 en {+1,-1}

% ----- Rotational kinematics (ZYX) -----
Rz = [ cos(psi) -sin(psi) 0;
       sin(psi)  cos(psi) 0;
       0         0        1 ];
Ry = [ cos(theta) 0 sin(theta);
       0          1 0;
      -sin(theta) 0 cos(theta) ];
Rx = [ 1 0 0;
       0 cos(phi) -sin(phi);
       0 sin(phi)  cos(phi) ];
R = Rz*Ry*Rx;   % Body ← Inertial 

% ----- Fuerzas en cuerpo -----
F_b  = [0; 0; Ttot];        % Total thrust in +Z_Body
g_I  = [0; 0; -g];          % Gravity in inertial frame (Z_inertial up)
g_b  = R.' * g_I;           % Gravity in body frame


v_b   = [u; v; w];
omega = [p; q; r];

F_drag = -P.Dv * v_b;
F_tot  = F_b + F_drag;

% Lineal acceleration (Body frame)
vdot   = g_b + (1/m)*F_tot - cross(omega, v_b);
%vdot = g_b + (1/m)*F_b - cross(omega, v_b);

% ----- Rotational force: Torques -----
% Torque by arms (r x F): applied r_i They are already referred to the CoM
F1 = [0;0;T1]; F2 = [0;0;T2]; F3 = [0;0;T3]; F4 = [0;0;T4];
tau_th = cross(r1,F1) + cross(r2,F2) + cross(r3,F3) + cross(r4,F4);

% Propeller reaction pair (yaw)
tau_z = kM * (sgn * Tvec);      % Scalar number
%tau   = tau_th + [0; 0; tau_z]; % Total torque in body frame
tau = tau_th + [0; 0; tau_z] - P.Domega * omega;
% Rotational dynamics
omegadot = J \ (tau - cross(omega, J*omega));
%omegadot = J \ (tau - cross(omega, J*omega));

% ----- Euler's Kinematics(ZYX) -----
cth = cos(theta);
if abs(cth) < 1e-6
    cth = sign(cth)*1e-6;       % Do not divide by ~0
end
Te = [ 1,  sin(phi)*tan(theta),  cos(phi)*tan(theta);
       0,  cos(phi),            -sin(phi);
       0,  sin(phi)/cth,         cos(phi)/cth ];
euldot = Te * omega;

% ----- Outputs -----
XDOT = [vdot; omegadot; euldot];
end
