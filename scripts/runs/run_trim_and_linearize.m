%%%Maestro-260326_revised (For GitHub)
function out = run_trim_and_linearize(route, doSim, Tstop, cfg)
% run_trim_and_linearize(route, doSim, Tstop, cfg)
%   route: 1 = Δw, 2 = Δu  (default 1)
%   doSim: true/false      (default false)
%   Tstop: (si doSim=true) (default StopTime del modelo)
%   cfg:   struct opcional con:
%          - cfg.UseTauTest (uint8 1=LQR, 2=tau_test)
%          - cfg.DeltaX0    (9x1) perturbación IC
%          - cfg.doBattery  (true/false)
%          - cfg.batch      (array de casos)
%
% Guarda resultados de batería en: battery_results.mat

    if nargin < 1 || isempty(route), route = 1; end
    if nargin < 2 || isempty(doSim), doSim = false; end
    if nargin < 3, Tstop = []; end
    if nargin < 4 || isempty(cfg), cfg = struct(); end

    % ----------------- Defaults cfg (sin comentar líneas) -----------------
    if ~isfield(cfg,'UseTauTest') || isempty(cfg.UseTauTest), cfg.UseTauTest = uint8(1); end
    if ~isfield(cfg,'DeltaX0')   || isempty(cfg.DeltaX0),   cfg.DeltaX0   = zeros(9,1); end
    if ~isfield(cfg,'doBattery') || isempty(cfg.doBattery), cfg.doBattery = false; end
    if ~isfield(cfg,'batch')     || isempty(cfg.batch),     cfg.batch     = default_batch(); end

    % ---- Defaults para tuning LQR actitud (si no se pasa cfg.lqr_att) ----
    if ~isfield(cfg,'lqr_att') || isempty(cfg.lqr_att)
        cfg.lqr_att = struct();
    end
    if ~isfield(cfg.lqr_att,'Q'), cfg.lqr_att.Q = []; end
    if ~isfield(cfg.lqr_att,'Rscale'), cfg.lqr_att.Rscale = []; end

    mdl = 'NonlinearModelSimulink';
    open_system(mdl);
    out = struct();

    %% 0) Bootstrap (evitar fallos de evaluación en bloques)
    if ~Simulink.data.existsInGlobal(mdl,'Kx_w'),     Simulink.data.assigninGlobal(mdl,'Kx_w',zeros(4,9)); end
    if ~Simulink.data.existsInGlobal(mdl,'Ki_vec'),   Simulink.data.assigninGlobal(mdl,'Ki_vec',zeros(4,1)); end
    if ~Simulink.data.existsInGlobal(mdl,'Ki_theta'), Simulink.data.assigninGlobal(mdl,'Ki_theta',0); end
    if ~Simulink.data.existsInGlobal(mdl,'Ki_phi'),   Simulink.data.assigninGlobal(mdl,'Ki_phi',0); end
    if ~Simulink.data.existsInGlobal(mdl,'Ki_mat'),   Simulink.data.assigninGlobal(mdl,'Ki_mat',zeros(4,2)); end

    % NUEVOS (cascada)
    if ~Simulink.data.existsInGlobal(mdl,'K_ang'),    Simulink.data.assigninGlobal(mdl,'K_ang',zeros(3,3)); end
    if ~Simulink.data.existsInGlobal(mdl,'K_rate'),   Simulink.data.assigninGlobal(mdl,'K_rate',zeros(3,3)); end

    if ~Simulink.data.existsInGlobal(mdl,'pqr_ref_hi'), Simulink.data.assigninGlobal(mdl,'pqr_ref_hi',[6;6;3]); end
    if ~Simulink.data.existsInGlobal(mdl,'pqr_ref_lo'), Simulink.data.assigninGlobal(mdl,'pqr_ref_lo',[-6;-6;-3]); end

    % (opcional) compatibilidad: si algún bloque viejo mira K_att
    if ~Simulink.data.existsInGlobal(mdl,'K_att'),    Simulink.data.assigninGlobal(mdl,'K_att',zeros(3,6)); end

    % IMPORTANTES: SIEMPRE setear desde cfg (así nunca se “queda” pegado)
    Simulink.data.assigninGlobal(mdl,'SelPath',   uint8(route));
    Simulink.data.assigninGlobal(mdl,'UseTauTest',uint8(cfg.UseTauTest));
    Simulink.data.assigninGlobal(mdl,'DeltaX0',   cfg.DeltaX0);

    % =========================
    % pqr_ref saturation limits (set from master)
    % =========================
    if ~isfield(cfg,'pqr_max') || isempty(cfg.pqr_max)
        % default guardrail (baseline)
        cfg.pqr_max = [6; 6; 3];   % [p_max; q_max; r_max] rad/s
    end

    pqr_max = double(cfg.pqr_max(:));
    if numel(pqr_max) ~= 3
        error('cfg.pqr_max must be 3x1: [p_max; q_max; r_max] rad/s');
    end

    pqr_ref_hi =  pqr_max;
    pqr_ref_lo = -pqr_max;

    Simulink.data.assigninGlobal(mdl,'pqr_ref_hi', pqr_ref_hi);
    Simulink.data.assigninGlobal(mdl,'pqr_ref_lo', pqr_ref_lo);

    % Guardar trazabilidad en out (para métricas y reporting)
    out.qmax_pitch = pqr_max(2);
    out.pqr_max    = pqr_max;

    % --- PREDEF: evitar que Constant4/5 fallen en el primer update ---
    if ~Simulink.data.existsInGlobal(mdl,'w_cmd_hi')
        Simulink.data.assigninGlobal(mdl,'w_cmd_hi', [100; 10; 10; 5]); % [N; N*m]
    end
    if ~Simulink.data.existsInGlobal(mdl,'w_cmd_lo')
        Simulink.data.assigninGlobal(mdl,'w_cmd_lo', [0; -10; -10; -5]); % [N; N*m]
    end

    % Dispara InitFcn
    set_param(mdl,'SimulationCommand','update');

    % --- Capturar T_max nominal calculado por Simulink (t=0) ---
    set_param(mdl,'SignalLogging','on');
    set_param(mdl,'SignalLoggingName','logsout');
    set_param(mdl,'SignalLoggingSaveFormat','Dataset');

    % StopTime=0 hace initialisation + outputs (suficiente para T_max)
    simOut0 = sim(mdl,'StopTime','0','SaveOutput','off','SaveTime','off');

    % Leer T_max de logsout de forma robusta
    sig = simOut0.logsout.get('T_max');   % debe existir, debe estar logeado en simulink si o si.
    ts  = sig.Values;
    d   = ts.Data;
    d   = squeeze(d);

    if isempty(ts)
        error('T_max está vacío en logsout. Revisa que la señal T_max esté marcada para logging.');
    end

    if isscalar(d)
        T_max_motor = repmat(double(d), 4, 1);
    elseif numel(d) == 4
        T_max_motor = double(d(:));
    else
        if size(d,2) == 4
            T_max_motor = double(d(end,:)).';
        elseif size(d,1) == 4
            T_max_motor = double(d(:,end));
        else
            error('Formato inesperado de T_max: size=%s', mat2str(size(d)));
        end
    end

    % Guardar en P y derivar bounds por geometría (M cambia con GA)
    Pp = Simulink.data.evalinGlobal(mdl,'P');
    Pp.T_max    = T_max_motor(:);           % 4x1
    Pp.w_max    = abs(Pp.M) * Pp.T_max;     % 4x1 -> [Ttot; tau_x; tau_y; tau_z] (cota conservadora)
    Pp.tau_max  = Pp.w_max(2:4);            % 3x1
    Pp.Ttot_max = Pp.w_max(1);
    Simulink.data.assigninGlobal(mdl,'P',Pp);

    % Caso trim por defecto
    if ~Simulink.data.existsInGlobal(mdl,'Trim_Point')
        Simulink.data.assigninGlobal(mdl,'Trim_Point',1);
    end

    %% 1) TRIM (fminsearch)
    X0_guess = zeros(9,1);

    if Simulink.data.existsInGlobal(mdl,'T_trim')
        T0_guess = Simulink.data.evalinGlobal(mdl,'T_trim');
    else
        P = Simulink.data.evalinGlobal(mdl,'P');
        T0_guess = (P.m*P.g/4)*ones(4,1);
    end

    Z0 = [X0_guess; T0_guess];
    opts = optimset('TolX',1e-10,'MaxFunEvals',4e4,'MaxIter',4e4,'Display','iter');
    [Z_init, FO] = fminsearch(@cost_trim, Z0, opts);

    X_init = Z_init(1:9);
    T_init = Z_init(10:13);

    Simulink.data.assigninGlobal(mdl,'X_trim',      X_init);
    Simulink.data.assigninGlobal(mdl,'T_trim_user', T_init);
    set_param(mdl,'SimulationCommand','update');

    % --- (A) T_max_nominal por motor desde el trim ---
    T_trim = T_init(:);                 % 4x1 (N)
    Tmax_mult = 2.0;                    % prueba inicial (2x hover). Ajustable.
    T_max_nominal = Tmax_mult * T_trim; % 4x1 (N)

    % seguridad mínima (NO usar esto para Bryson tau_max, solo evita NaNs)
    T_max_nominal = max(T_max_nominal, 1e-6);

    % guardarlo en P (y/o variable suelta)
    Pp = Simulink.data.evalinGlobal(mdl,'P');
    Pp.T_max_nominal = T_max_nominal;   % 4x1
    Simulink.data.assigninGlobal(mdl,'P',Pp);

    % (opcional) también como variable global directa si tu bloque la usa así
    Simulink.data.assigninGlobal(mdl,'T_max_nominal', T_max_nominal);

    % --- RE-capturar T_max tras el update del trim (InitFcn pisa P) ---
    set_param(mdl,'SignalLogging','on');
    set_param(mdl,'SignalLoggingName','logsout');
    set_param(mdl,'SignalLoggingSaveFormat','Dataset');

    % =======================
    % SATURADOR DINÁMICO EN w-SPACE (robusto)
    % w = [Ttot; tau_x; tau_y; tau_z]
    % =======================

    % 1) Recupera M (mixer en w-space) SIEMPRE desde P (o del global si lo guardaste)
    Pp = Simulink.data.evalinGlobal(mdl,'P');

    if isfield(Pp,'M') && ~isempty(Pp.M)
        Mmix = double(Pp.M);
    elseif exist('M','var') && ~isempty(M)
        Mmix = double(M);
    else
        error('No encuentro el mixer M. Asegura que buildP/InitFcn guarda P.M o que M existe en el maestro.');
    end

    % 2) Recupera T_max_nominal (4x1) o reconstruye desde T_init
    if Simulink.data.existsInGlobal(mdl,'T_max_nominal')
        T_max_nominal = Simulink.data.evalinGlobal(mdl,'T_max_nominal');
        T_max_nominal = double(T_max_nominal(:));
    else
        % fallback: 2x hover del trim (T_init debe existir 4x1)
        T_max_nominal = double(2.0 * T_init(:));
    end
    if numel(T_max_nominal) ~= 4
        error('T_max_nominal debe ser 4x1. size=%s', mat2str(size(T_max_nominal)));
    end

    % 3) w_max NOMINAL (cota L1 conservadora)
    w_max_nominal = abs(Mmix) * T_max_nominal;   % 4x1  [N; N*m]
    w_max_nominal = double(w_max_nominal(:));

    % 4) Aplica margin UNA SOLA VEZ (para evitar chattering)
    if ~isfield(cfg,'wSatMargin') || isempty(cfg.wSatMargin)
        cfg.wSatMargin = 0.98;
    end
    w_max_nominal = double(cfg.wSatMargin) * w_max_nominal;

    disp('[DEBUG] has P.M?'); disp(isfield(Pp,'M') && ~isempty(Pp.M));
    disp('[DEBUG] size(P.M)'); if isfield(Pp,'M'), disp(size(Pp.M)); end

    % 5) Upper/Lower para SATURAR w_cmd (ABSOLUTO)
    w_cmd_hi = [ w_max_nominal(1);
                 w_max_nominal(2);
                 w_max_nominal(3);
                 w_max_nominal(4) ];

    w_cmd_lo = [ 0;
                -w_max_nominal(2);
                -w_max_nominal(3);
                -w_max_nominal(4) ];

    % 6) Exportar como variables globales para usarlas en el bloque Saturation de Simulink (UNA SOLA VEZ)
    Simulink.data.assigninGlobal(mdl,'w_cmd_hi', w_cmd_hi);
    Simulink.data.assigninGlobal(mdl,'w_cmd_lo', w_cmd_lo);

    % 7) Guardar trazabilidad dentro de P (UNA SOLA VEZ)
    Pp.w_cmd_hi = w_cmd_hi;
    Pp.w_cmd_lo = w_cmd_lo;
    Simulink.data.assigninGlobal(mdl,'P',Pp);

    % --- Re-capturar T_max tras límites definitivos (si lo quieres mantener) ---
    simOut0 = sim(mdl,'StopTime','0','SaveOutput','off','SaveTime','off');

    sig = simOut0.logsout.get('T_max');
    d   = squeeze(sig.Values.Data);

    if isempty(d)
        error('T_max vacío en logsout tras update del trim.');
    end

    if isscalar(d)
        T_max_motor = repmat(double(d),4,1);
    elseif numel(d)==4
        T_max_motor = double(d(:));
    else
        if size(d,2)==4
            T_max_motor = double(d(end,:)).';
        elseif size(d,1)==4
            T_max_motor = double(d(:,end));
        else
            error('Formato inesperado T_max: size=%s', mat2str(size(d)));
        end
    end

    Pp = Simulink.data.evalinGlobal(mdl,'P');
    Pp.T_max    = T_max_motor(:);
    Pp.w_max    = abs(Pp.M) * Pp.T_max;
    Pp.tau_max  = Pp.w_max(2:4);
    Pp.Ttot_max = Pp.w_max(1);
    Simulink.data.assigninGlobal(mdl,'P',Pp);

    XDOT_star = NonlinearModel2_RD(X_init, T_init);
    fprintf('||XDOT_star|| = %.3e\n', norm(XDOT_star));
    fprintf('T_init [N] = [%s]\n', num2str(T_init(:).','%.4f '));

    %% 2) Linealización implícita (continuo)
    Xdot0       = NonlinearModel2_RD(X_init, T_init);
    [E, Ad, Bd] = linearize_implicit_RD(@NonlinearModel2_RD_implicit, Xdot0, X_init, T_init);

    A = Ad; B = Bd;
    C = eye(9); D = zeros(9,4);
    sys = ss(A,B,C,D);

    %% 3) Cambio de base a w y diagnóstico M
    M    = Simulink.data.evalinGlobal(mdl,'M');
    Minv = Simulink.data.evalinGlobal(mdl,'Minv');

    s     = svd(M);
    condM = s(1)/s(end);
    rankM = rank(M);
    fprintf('\nM: rank=%d, cond=%.2e, min singular=%.3e\n', rankM, condM, s(end));

    Bw = B * Minv;

    %%
    %% 4) LQR cascada: Outer (ang->pqr_ref) + Inner (rates->tau)

    % índices
    ir = [4 5 6];     % p q r
    ia = [7 8 9];     % phi theta psi

    % torques en base w
    Btau = Bw(:,2:4); % tau_x tau_y tau_z

    % --------------------------------------------------------------------------------------
    % 4A) INNER: rates -> tau
    % ---------------------------------------------------------------------------------------
    Ar = A(ir,ir);
    Br = Btau(ir,:);      % 3x3

    % Defaults cfg.lqr_rate
    if ~isfield(cfg,'lqr_rate') || isempty(cfg.lqr_rate), cfg.lqr_rate = struct(); end
    if ~isfield(cfg.lqr_rate,'Q'), cfg.lqr_rate.Q = []; end
    if ~isfield(cfg.lqr_rate,'Rscale'), cfg.lqr_rate.Rscale = []; end
    if ~isfield(cfg.lqr_rate,'Rmult'), cfg.lqr_rate.Rmult = 2; end
    if ~isfield(cfg.lqr_rate,'YawLessAgg'), cfg.lqr_rate.YawLessAgg = 2; end % menor que el lqr_ang

    % Qrate (penaliza fuerte p,q,r para matar ringing)
    if isempty(cfg.lqr_rate.Q)
        Qp = 120; Qq = 120; Qr = 250;      % racing-default (ajustable)
        Qrate = diag([Qp Qq Qr]);
    else
        if isvector(cfg.lqr_rate.Q) && numel(cfg.lqr_rate.Q)==3
            Qrate = diag(cfg.lqr_rate.Q(:).');
        else
            Qrate = cfg.lqr_rate.Q;
        end
    end

    % -------------------------- Fix A robusto (Bryson tau_max) --------------------------
    % Construir tau_max a partir del mixer M y el límite de thrust fijo T_max_nominal.
    % Esto evita depender de Pp.tau_max (que puede llegar a 0 y apagar el control).

    if Simulink.data.existsInGlobal(mdl,'T_max_nominal')
        T_max_nominal = Simulink.data.evalinGlobal(mdl,'T_max_nominal');
        T_max_nominal = double(T_max_nominal(:));
    else
        % fallback: si por alguna razón no existe, usa 2x hover del trim
        T_max_nominal = double(2.0 * T_init(:));
    end

    if numel(T_max_nominal) ~= 4
        error('T_max_nominal debe ser 4x1. Actualmente size=%s', mat2str(size(T_max_nominal)));
    end

    w_max_nominal = abs(M) * T_max_nominal;   % [N; N*m] (cota por suma abs)
    tau_est = double(w_max_nominal(2:4));     % [tau_x; tau_y; tau_z] en N*m

    % ------------------- Micropaso: guardrails físicos (floor + cap) -------------------
    tau_floor = [0.05; 0.05; 0.02];          % N*m  (roll, pitch, yaw)
    tau_cap   = [0.30; 0.30; 0.12];          % N*m  (roll, pitch, yaw)

    % clamp robusto
    tau_max = min(max(tau_est, tau_floor), tau_cap);

    disp('M yaw row (M(4,:)):' ); disp(M(4,:));
    disp('sum(abs(M(4,:))):' ); disp(sum(abs(M(4,:))));
    disp('T_max_nominal:' ); disp(T_max_nominal.');
    disp('tau_est (pre-clamp):'); disp(tau_est.');

    % knob opcional: penaliza más aunque haya mucha autoridad (sube Rrate global)
    if ~isfield(cfg.lqr_rate,'RhardMult') || isempty(cfg.lqr_rate.RhardMult)
        cfg.lqr_rate.RhardMult = 1.0;        % 1..20
    end

    Rbase = cfg.lqr_rate.RhardMult * diag(1./(tau_max.^2));   % 3x3 SIEMPRE

    % Rscale SIEMPRE 3x3
    if isempty(cfg.lqr_rate.Rscale)
        Rscale = eye(3);
    else
        if isvector(cfg.lqr_rate.Rscale)
            v = double(cfg.lqr_rate.Rscale(:));
            if numel(v) == 4, v = v(1:3); end
            Rscale = diag(v(1:3));
        else
            Rscale = double(cfg.lqr_rate.Rscale);
            Rscale = Rscale(1:3,1:3);
        end
    end

    Rrate = cfg.lqr_rate.Rmult * (Rscale * Rbase);
    Rrate(3,3) = cfg.lqr_rate.YawLessAgg * Rrate(3,3);

    % ---------------------------------------------------------------
    disp('--- DEBUG INNER SCALE ---');
    disp('tau_max (N*m):'); disp(tau_max.');
    disp('Rrate diag:');    disp(diag(Rrate).');
    disp('Br (rates rows):'); disp(Br);
    disp('||Br||_fro:');    disp(norm(Br,'fro'));

    K_rate = lqr(Ar, Br, Qrate, Rrate);
    K_rate = double(K_rate);

    fprintf('\nEig INNER (Ar - Br*K_rate):\n');
    disp(eig(Ar - Br*K_rate).');

    Simulink.data.assigninGlobal(mdl,'K_rate', K_rate);

    % -----------------------------------------------------------------------------------------
    % 4B) OUTER: angles -> pqr_ref (virtual input)
    % ----------------------------------------------------------------------------------------
    Aang = A(ia,ia);      % normalmente ~0 cerca hover
    Bang = A(ia,ir);      % mapea pqr -> eulerdot (≈I si ángulos pequeños)

    % Defaults cfg.lqr_ang
    if ~isfield(cfg,'lqr_ang') || isempty(cfg.lqr_ang), cfg.lqr_ang = struct(); end
    if ~isfield(cfg.lqr_ang,'Q'), cfg.lqr_ang.Q = []; end
    if ~isfield(cfg.lqr_ang,'R'), cfg.lqr_ang.R = []; end
    if ~isfield(cfg.lqr_ang,'Rmult'), cfg.lqr_ang.Rmult = 2.0; end
    if ~isfield(cfg.lqr_ang,'YawLessAgg'), cfg.lqr_ang.YawLessAgg = 10; end

    % Qang: ángulos (psi suave)
    if isempty(cfg.lqr_ang.Q)
        Qphi = 6; Qtheta = 6; Qpsi = 0.8;
        Qang = diag([Qphi Qtheta Qpsi]);
    else
        if isvector(cfg.lqr_ang.Q) && numel(cfg.lqr_ang.Q)==3
            Qang = diag(cfg.lqr_ang.Q(:).');
        else
            Qang = cfg.lqr_ang.Q;
        end
    end

    % Rang: penaliza pqr_ref (virtual). Más grande => outer menos agresivo.
    if isempty(cfg.lqr_ang.R)
        Rang = diag([1 1 1]);
    else
        if isvector(cfg.lqr_ang.R) && numel(cfg.lqr_ang.R)==3
            Rang = diag(cfg.lqr_ang.R(:).');
        else
            Rang = cfg.lqr_ang.R;
        end
    end
    Rang = cfg.lqr_ang.Rmult * Rang;
    Rang(3,3) = cfg.lqr_ang.YawLessAgg * Rang(3,3);

    K_ang = lqr(Aang, Bang, Qang, Rang);
    K_ang = double(K_ang);

    fprintf('\nEig OUTER (Aang - Bang*K_ang):\n');
    disp(eig(Aang - Bang*K_ang).');

    Simulink.data.assigninGlobal(mdl,'K_ang', K_ang);

    % ---------------------------
    % (Opcional) Compatibilidad con tu bloque viejo:
    % K_att = [K_ang  K_rate] en orden [phi theta psi p q r]
    % ---------------------------
    K_att = [K_ang  K_rate];
    Simulink.data.assigninGlobal(mdl,'K_att', K_att);

    % guardar en out
    out.K_rate = K_rate; out.Ar = Ar; out.Br = Br; out.Qrate = Qrate; out.Rrate = Rrate;
    out.K_ang  = K_ang;  out.Aang = Aang; out.Bang = Bang; out.Qang = Qang; out.Rang = Rang;

    %% 5) (Opcional) simulación única
    if doSim
        if isempty(Tstop), Tstop = get_param(mdl,'StopTime'); end
        simIn = Simulink.SimulationInput(mdl);
        simIn = simIn.setModelParameter('StopTime', num2str(Tstop));
        simOut = sim(simIn);
        out.simOut = simOut;
    end

    %% 6) Batería automática
    if cfg.doBattery
        battery = cfg.batch;
        out.batch = repmat(struct(), numel(battery), 1);

        for i = 1:numel(battery)
            Simulink.data.assigninGlobal(mdl,'UseTauTest',uint8(battery(i).UseTauTest));
            Simulink.data.assigninGlobal(mdl,'DeltaX0',battery(i).DeltaX0);
            set_param(mdl,'SimulationCommand','update');

            simIn = Simulink.SimulationInput(mdl);
            simIn = simIn.setModelParameter('StopTime', num2str(battery(i).Tstop));
            simOut = sim(simIn);

            % Guardar logs (logsout) + metadatos
            out.batch(i).name       = battery(i).name;
            out.batch(i).UseTauTest = uint8(battery(i).UseTauTest);
            out.batch(i).DeltaX0    = battery(i).DeltaX0;
            out.batch(i).simOut     = simOut;

            % Si usas Signal Logging “Log Selected Signals”, MATLAB lo deja en logsout
            if isprop(simOut,'logsout') && ~isempty(simOut.logsout)
                out.batch(i).logsout = simOut.logsout;
            end
        end

        save('battery_results.mat','out','cfg','-v7.3');
    end

    %% 7) Empaquetar resultados (lineal)
    out.route  = route;
    out.X_init = X_init;
    out.T_init = T_init;
    out.FO     = FO;

    out.A = A; out.B = B; out.C = C; out.D = D; out.sys = sys;
    out.E = E; out.Ad = Ad; out.Bd = Bd;

    out.M = M; out.Minv = Minv; out.Bw = Bw;
    out.condM = condM; out.rankM = rankM;

    out.K_att = K_att;
end

% =================== Batch default "racing" ===================
function batch = default_batch()

    deg  = pi/180;
    dps  = deg; % deg/s -> rad/s
    z9   = zeros(9,1);

    % indices X = [u v w p q r phi theta psi]
    i_p=4; i_q=5; i_r=6; i_phi=7; i_theta=8; i_psi=9;

    % ✅ IMPORTANTE: inicializar como struct vacío (no como [])
    cases = struct('name',{},'UseTauTest',{},'DeltaX0',{},'Tstop',{});

    % --- ÁNGULOS (IC) ---
    cases(end+1) = mk('IC_roll_5deg' , 1, setv(z9,i_phi,   5*deg), 1.0);
    cases(end+1) = mk('IC_roll_10deg', 1, setv(z9,i_phi,  10*deg), 1.2);
    cases(end+1) = mk('IC_roll_20deg', 1, setv(z9,i_phi,  20*deg), 1.5);

    cases(end+1) = mk('IC_pitch_5deg' ,1, setv(z9,i_theta,  5*deg), 1.0);
    cases(end+1) = mk('IC_pitch_10deg',1, setv(z9,i_theta, 10*deg), 1.2);
    cases(end+1) = mk('IC_pitch_20deg',1, setv(z9,i_theta, 20*deg), 1.5);

    cases(end+1) = mk('IC_yaw_10deg',  1, setv(z9,i_psi,  10*deg), 1.8);
    cases(end+1) = mk('IC_yaw_20deg',  1, setv(z9,i_psi,  20*deg), 2.2);

    % --- RATES (IC) ---
    cases(end+1) = mk('IC_p_300dps', 1, setv(z9,i_p, 300*dps), 1.0);
    cases(end+1) = mk('IC_p_600dps', 1, setv(z9,i_p, 600*dps), 1.2);

    cases(end+1) = mk('IC_q_300dps', 1, setv(z9,i_q, 300*dps), 1.0);
    cases(end+1) = mk('IC_q_600dps', 1, setv(z9,i_q, 600*dps), 1.2);

    cases(end+1) = mk('IC_r_250dps', 1, setv(z9,i_r, 250*dps), 1.5);
    cases(end+1) = mk('IC_r_500dps', 1, setv(z9,i_r, 500*dps), 1.8);

    % --- MIX (ángulo + rate) ---
    v = z9; v(i_phi)=10*deg; v(i_p)=300*dps;
    cases(end+1) = mk('IC_roll10_p300', 1, v, 1.5);

    v = z9; v(i_theta)=10*deg; v(i_q)=300*dps;
    cases(end+1) = mk('IC_pitch10_q300', 1, v, 1.5);

    v = z9; v(i_psi)=10*deg; v(i_r)=250*dps;
    cases(end+1) = mk('IC_yaw10_r250', 1, v, 2.0);

    batch = cases;
end

function s = mk(name, UseTauTest, DeltaX0, Tstop)
    s = struct('name',name,'UseTauTest',UseTauTest,'DeltaX0',DeltaX0,'Tstop',Tstop);
end

function v = setv(v, idx, val)
    v(idx) = val;
end