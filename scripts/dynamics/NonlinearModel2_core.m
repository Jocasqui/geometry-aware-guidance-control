function XDOT = NonlinearModel2_core(X, T, P)
% NonlinearModel2_core
% Dinámica 6DoF de un quadcopter en marco cuerpo con ángulos de Euler ZYX.
% Convenciones:
%  - Estados X = [u v w p q r phi theta psi]'
%  - Entradas T = [T1 T2 T3 T4]' (empujes de cada motor en N)
%  - El empuje actúa en +Z_cuerpo
%  - La gravedad es [0 0 -g] en inercial (Z_inercial hacia arriba)
%  - P contiene: m, J (3x3), r1..r4 (respecto a CoM), kM, spins(4x1), g

% ----- Desempaquetar estados -----
u = X(1);  v = X(2);  w = X(3);
p = X(4);  q = X(5);  r = X(6);
phi = X(7); theta = X(8); psi = X(9);

% ----- Entradas (empujes por motor, N) -----
T1 = T(1); T2 = T(2); T3 = T(3); T4 = T(4);
Tvec = [T1;T2;T3;T4];
Ttot = sum(Tvec);            % empuje total [N]

% ----- Parámetros -----
m  = P.m;                    % masa [kg]
J  = P.J;                    % matriz de inercia 3x3 [kg·m^2]
g  = P.g;                    % gravedad [m/s^2]
r1 = P.r1; r2 = P.r2; r3 = P.r3; r4 = P.r4;   % posiciones respecto al CoM [m]
kM = P.kM;                                  % [N·m/N]
sgn = P.spins(:).';                         % 1x4 en {+1,-1}

% ----- Cinemática de rotación (ZYX) -----
Rz = [ cos(psi) -sin(psi) 0;
       sin(psi)  cos(psi) 0;
       0         0        1 ];
Ry = [ cos(theta) 0 sin(theta);
       0          1 0;
      -sin(theta) 0 cos(theta) ];
Rx = [ 1 0 0;
       0 cos(phi) -sin(phi);
       0 sin(phi)  cos(phi) ];
R = Rz*Ry*Rx;   % cuerpo ← inercial (ojo: usamos R' para pasar gravedad a cuerpo)

% ----- Fuerzas en cuerpo -----
F_b  = [0; 0; Ttot];        % empuje total en +Z_cuerpo
g_I  = [0; 0; -g];          % gravedad en inercial (Z_inercial hacia arriba)
g_b  = R.' * g_I;           % gravedad expresada en cuerpo


v_b   = [u; v; w];
omega = [p; q; r];

F_drag = -P.Dv * v_b;
F_tot  = F_b + F_drag;

% Aceleración lineal (marco cuerpo)
vdot   = g_b + (1/m)*F_tot - cross(omega, v_b);
%vdot = g_b + (1/m)*F_b - cross(omega, v_b);

% ----- Torques -----
% Torques por brazo (r x F): usa r_i ya referidos al CoM
F1 = [0;0;T1]; F2 = [0;0;T2]; F3 = [0;0;T3]; F4 = [0;0;T4];
tau_th = cross(r1,F1) + cross(r2,F2) + cross(r3,F3) + cross(r4,F4);

% Par de reacción de hélices (yaw)
tau_z = kM * (sgn * Tvec);      % escalar
%tau   = tau_th + [0; 0; tau_z]; % torque total en cuerpo
tau = tau_th + [0; 0; tau_z] - P.Domega * omega;
% Dinámica rotacional
omegadot = J \ (tau - cross(omega, J*omega));
%omegadot = J \ (tau - cross(omega, J*omega));

% ----- Cinemática de Euler (ZYX) -----
cth = cos(theta);
if abs(cth) < 1e-6
    cth = sign(cth)*1e-6;       % evita división por ~0
end
Te = [ 1,  sin(phi)*tan(theta),  cos(phi)*tan(theta);
       0,  cos(phi),            -sin(phi);
       0,  sin(phi)/cth,         cos(phi)/cth ];
euldot = Te * omega;

% ----- Salida -----
XDOT = [vdot; omegadot; euldot];
end
