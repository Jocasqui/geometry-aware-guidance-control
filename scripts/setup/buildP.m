%%%BuildP
function P = buildP(mdl)
%BUILD P  Construye la estructura de parámetros P desde el diccionario/workspace.
% Firma híbrida: si no pasas 'mdl', usa bdroot.
%
% Campos esperados en el diccionario/model workspace:
%   alpha,beta [rad], la1,la2,lb1,lb2 [m],
%   xcm,ycm,zcm [m], m [kg], Ixx,Iyy,Izz [kg·m^2],
%   kM [N·m/N], spins (4x1, ±1), g [m/s^2]

    if nargin==0 || isempty(mdl)
        mdl = bdroot;   % modelo actual
    end

    % === 1) Leer primitivas ===
    alpha = Simulink.data.evalinGlobal(mdl,'alpha');   % rad
    beta  = Simulink.data.evalinGlobal(mdl,'beta');    % rad
    la1   = Simulink.data.evalinGlobal(mdl,'la1');     % m
    la2   = Simulink.data.evalinGlobal(mdl,'la2');     % m
    lb1   = Simulink.data.evalinGlobal(mdl,'lb1');     % m
    lb2   = Simulink.data.evalinGlobal(mdl,'lb2');     % m
    xcm   = Simulink.data.evalinGlobal(mdl,'xcm');     % m
    ycm   = Simulink.data.evalinGlobal(mdl,'ycm');     % m
    zcm   = Simulink.data.evalinGlobal(mdl,'zcm');     % m
    m     = Simulink.data.evalinGlobal(mdl,'m');       % kg
    Ixx   = Simulink.data.evalinGlobal(mdl,'Ixx');     % kg·m^2
    Iyy   = Simulink.data.evalinGlobal(mdl,'Iyy');     % kg·m^2
    Izz   = Simulink.data.evalinGlobal(mdl,'Izz');     % kg·m^2
    kM    = Simulink.data.evalinGlobal(mdl,'kM');      % N·m/N
    spins = Simulink.data.evalinGlobal(mdl,'spins');   % 4x1 ±1
    g     = Simulink.data.evalinGlobal(mdl,'g');       % m/s^2

    % === 2) Normaliza spins a ±1 (columna) ===
    spins = double(spins(:));
    spins(spins>=0) = +1;
    spins(spins< 0) = -1;

    % === 3) Posiciones geométricas (respecto al centro geométrico) ===
    % Diagonal A (alpha): motores 1 y 3
    r1_geom = [ +la1*cos(alpha);  +la1*sin(alpha); 0 ];
    r3_geom = [ -la2*cos(alpha);  -la2*sin(alpha); 0 ];
    % Diagonal B (beta): motores 2 y 4
    r2_geom = [ +lb1*cos(beta );  +lb1*sin(beta ); 0 ];
    r4_geom = [ -lb2*cos(beta );  -lb2*sin(beta ); 0 ];

    % === 4) Llevar a coordenadas respecto al CoM ===
    r_cm = [xcm; ycm; zcm];
    r1 = r1_geom - r_cm;
    r2 = r2_geom - r_cm;
    r3 = r3_geom - r_cm;
    r4 = r4_geom - r_cm;

    % === 5) Montar P básico ===
    P.g = g;
    P.m = m;
    P.J = diag([Ixx Iyy Izz]);
    P.r1 = r1;  P.r2 = r2;  P.r3 = r3;  P.r4 = r4;
    P.r_cm = r_cm;
    P.kM = kM;
    P.spins = spins;
    P.alpha = alpha;
    P.beta  = beta;
    P.la1 = la1;  
    P.la2 = la2;
    P.lb1 = lb1;  
    P.lb2 = lb2;

    % === Rozamientos lineales desde diccionario ===
    P.Dv     = Simulink.data.evalinGlobal(mdl,'Dv');       % 3x3, N/(m/s)
    P.Domega = Simulink.data.evalinGlobal(mdl,'Domega');   % 3x3, N·m/(rad/s)

% === Thrust bounds (T_max) desde workspace/diccionario ===
% Nota: T_max debe ser 4x1 (N) y representa el empuje máximo por motor
% usado por el saturador "Dynamic - Thrust". Si no existe, se deja vacío
% y se calcula en InitFcn si procede.
try
    T_max = Simulink.data.evalinGlobal(mdl,'T_max');   % 4x1 (N)
    P.T_max = double(T_max(:));
catch
    P.T_max = [];
end

    % === 6) Construir Mixer M y verificar ===
    M = [ 1,    1,    1,    1;
          r1(2), r2(2), r3(2), r4(2);          % tau_x = sum(y_i T_i)
         -r1(1),-r2(1),-r3(1),-r4(1);          % tau_y = -sum(x_i T_i)
          kM*spins.'                           % tau_z = kM*sum(s_i T_i)
        ];
    s = svd(M); minsig = s(end); condM = s(1)/max(minsig,eps);
    rk = rank(M);

    % === 7) Arreglo automático si M es singular/muy mala ===
    applied_fix = false;
    if rk < 4 || minsig < 1e-8
        % Fix típico de quad en X: forzar beta = -alpha sólo para la diagonal B
        beta_eff = -alpha;
        r2_geom = [ +lb1*cos(beta_eff);  +lb1*sin(beta_eff); 0 ];
        r4_geom = [ -lb2*cos(beta_eff);  -lb2*sin(beta_eff); 0 ];
        r2 = r2_geom - r_cm;
        r4 = r4_geom - r_cm;

        % Recalcular M con el fix
        M = [ 1,    1,    1,    1;
              r1(2), r2(2), r3(2), r4(2);
             -r1(1),-r2(1),-r3(1),-r4(1);
              kM*spins.' ];
        s = svd(M); minsig = s(end); condM = s(1)/max(minsig,eps);
        rk = rank(M);

        % Actualiza P con el fix aplicado
        P.r2 = r2; P.r4 = r4;
        P.beta_eff = beta_eff;
        applied_fix = true;
    end

    % === 8) Diagnóstico final y guardado en P ===
    if rk < 4 || minsig < 1e-8
        warning('buildP:Msingular', ...
            'M sigue singular/mal condicionada (rank=%d, minσ=%.3e, cond≈%.2e). Revisa brazos, CoM y spins.', ...
            rk, minsig, condM);
    elseif applied_fix
        warning('buildP:AutoFix', ...
            'Se aplicó fix automático: beta = -alpha (beta_eff=%.4f rad). rank(M)=%d, cond≈%.2e.', ...
            P.beta_eff, rk, condM);
    end

    P.M = M;
    P.condM = condM;
    P.rankM = rk;


% === 9) Bounds del wrench derivados de M y T_max (se actualizan con la geometría) ===
if ~isempty(P.T_max) && numel(P.T_max)==4
    P.w_max    = abs(P.M) * P.T_max;   % 4x1 -> [Ttot; tau_x; tau_y; tau_z] (cota conservadora)
    P.tau_max  = P.w_max(2:4);         % 3x1
    P.Ttot_max = P.w_max(1);
else
    P.w_max    = [];
    P.tau_max  = [];
    P.Ttot_max = [];
end

end
