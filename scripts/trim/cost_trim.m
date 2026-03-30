function FO = cost_trim(Z)
% Z = [X(1:9); T(10:13)]  con T en N
X = Z(1:9);
T = Z(10:13);

% =========== model parameters ===================
mdl   = bdroot;    % modelo actual
P     = Simulink.data.evalinGlobal(mdl,'P');
Act_Kp= Simulink.data.evalinGlobal(mdl,'Act_Kp');

% =========== objectives/scenarios ===============
Trim_Point = Simulink.data.evalinGlobal(bdroot,'Trim_Point');   % 1=Hover, 2=Forward, 3=Start...

% ====== Common values ======
% Frome pure dynamic calculations
XDOT = NonlinearModel2_RD(X, T);

% ====== Physical thrust limits (you can replace this with a variable ceiling T_max(t) if you have one)
Tmax = Act_Kp;                 % N, by motor (nominal value)
Tmin = 0;                      % N, by motor (or T_idle)
viol_low  = min(0, T - Tmin);  % < 0 applied when it falls below Tmin
viol_high = max(0, T - Tmax);  % > 0 applied when it exceeds Tmax

% ====== COST BY CASE ======
switch Trim_Point
    case 1     % ===== HOVER =====
        % Hover with a rise (or 0 if you don't want a rise)
        w_ref = 0;            % m/s  (0 if hover is stationary)
        % weights (Adjust scales)
        w_dyn   = 1.0;        % dynamic weight (XDOT)
        w_w     = 0.5;        % vertical speed tracking
        w_rates = 0.2;        % p,q,r ~ 0
        w_att   = 0.2;        % φ,θ ~ 0  (ψ sin peso: yaw libre)
        w_sat   = 50.0;       % penalty for exceeding T limits (severe)

        % ============Terms=======================
        J_dyn   = XDOT.'*XDOT;
        J_w     = (X(3) - w_ref)^2;
        J_rates = X(4)^2 + X(5)^2 + X(6)^2;
        J_att   = X(7)^2 + X(8)^2;     % φ, θ
        J_sat   = sum(viol_low.^2 + viol_high.^2);

        FO = w_dyn*J_dyn + w_w*J_w + w_rates*J_rates + w_att*J_att + w_sat*J_sat;

    case 2     % ===== FORWARD Flight =====
        % “Racing tilt”: θ ≈ 85° y “Fordware speed” ~ w-component in the body.
        Vref   = 50;               % m/s
        theta_ref = 85*pi/180;     % rad
        w_dyn   = 1.0;  w_spd=0.5; w_rates=0.2; w_att=0.1; w_sat=50;

        J_dyn   = XDOT.'*XDOT;
        J_spd   = (X(3) - Vref)^2;              % using “w” as a “veil” for tilt
        J_rates = X(4)^2 + X(5)^2 + X(6)^2;
        J_att   = (X(7))^2 + (X(8)-theta_ref)^2; % φ~0, θ~85°
        J_sat   = sum(viol_low.^2 + viol_high.^2);

        FO = w_dyn*J_dyn + w_spd*J_spd + w_rates*J_rates + w_att*J_att + w_sat*J_sat;

    otherwise
        error('Trim_Point not suported');
end
end
