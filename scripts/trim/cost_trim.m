function FO = cost_trim(Z)
% Z = [X(1:9); T(10:13)]  con T en N
X = Z(1:9);
T = Z(10:13);

% --- parámetros útiles del modelo ---
mdl   = bdroot;    % modelo actual
P     = Simulink.data.evalinGlobal(mdl,'P');
Act_Kp= Simulink.data.evalinGlobal(mdl,'Act_Kp');

% ==== OBJETIVOS / ESCENARIO ====
Trim_Point = Simulink.data.evalinGlobal(bdroot,'Trim_Point');   % 1=Hover, 2=Forward, 3=Start...

% ====== COMÚN ======
% Derivadas (dinámica pura)
XDOT = NonlinearModel2_RD(X, T);

% Límites físicos de empuje (puedes sustituir por techo variable T_max(t) si lo tienes)
Tmax = Act_Kp;                 % N, por motor (condición nominal)
Tmin = 0;                      % N, por motor (o T_idle)
viol_low  = min(0, T - Tmin);  % < 0 cuando hay violación por abajo
viol_high = max(0, T - Tmax);  % > 0 cuando hay violación por arriba

% ====== COSTE POR CASO ======
switch Trim_Point
    case 1     % ===== HOVER =====
        % Hover con subida (o 0 si no quieres ascenso)
        w_ref = 0;            % m/s  (pon 0 si quieres hover estacionario)
        % pesos (ajusta escalas)
        w_dyn   = 1.0;        % peso dinámica (XDOT)
        w_w     = 0.5;        % seguimiento velocidad vertical
        w_rates = 0.2;        % p,q,r ~ 0
        w_att   = 0.2;        % φ,θ ~ 0  (ψ sin peso: yaw libre)
        w_sat   = 50.0;       % penalización por violar límites T (fuerte)

        % Términos
        J_dyn   = XDOT.'*XDOT;
        J_w     = (X(3) - w_ref)^2;
        J_rates = X(4)^2 + X(5)^2 + X(6)^2;
        J_att   = X(7)^2 + X(8)^2;     % φ, θ
        J_sat   = sum(viol_low.^2 + viol_high.^2);

        FO = w_dyn*J_dyn + w_w*J_w + w_rates*J_rates + w_att*J_att + w_sat*J_sat;

    case 2     % ===== FORWARD (plantilla) =====
        % “Racing tilt”: θ ≈ 85° y “velocidad hacia adelante” ~ componente w en cuerpo.
        Vref   = 50;               % m/s
        theta_ref = 85*pi/180;     % rad
        w_dyn   = 1.0;  w_spd=0.5; w_rates=0.2; w_att=0.1; w_sat=50;

        J_dyn   = XDOT.'*XDOT;
        J_spd   = (X(3) - Vref)^2;              % usando w como “velo” por tilt
        J_rates = X(4)^2 + X(5)^2 + X(6)^2;
        J_att   = (X(7))^2 + (X(8)-theta_ref)^2; % φ~0, θ~85°
        J_sat   = sum(viol_low.^2 + viol_high.^2);

        FO = w_dyn*J_dyn + w_spd*J_spd + w_rates*J_rates + w_att*J_att + w_sat*J_sat;

    otherwise
        error('Trim_Point no soportado');
end
end
