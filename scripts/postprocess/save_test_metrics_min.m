function metrics = save_test_metrics_min(out, logs, test_id, opts)
% save_test_metrics_min(out, logs, test_id, opts)
% Unified metrics for Pitch/Roll/Yaw using 4-step (+ - + -) tests.
%
% opts (optional):
%   opts.axis = "pitch" (default) | "roll" | "yaw"
%   opts.t0=1.0, opts.Ton=0.8, opts.Toff=1.2, opts.nSteps=4
%   opts.clipTol=0.05, opts.plateauFrac=0.25

if nargin < 4 || isempty(opts), opts = struct(); end
if ~isfield(opts,'axis') || isempty(opts.axis), opts.axis = "pitch"; end
if ~isfield(opts,'t0')   || isempty(opts.t0),   opts.t0   = 1.0; end
if ~isfield(opts,'Ton')  || isempty(opts.Ton),  opts.Ton  = 0.8; end
if ~isfield(opts,'Toff') || isempty(opts.Toff), opts.Toff = 1.2; end
if ~isfield(opts,'nSteps') || isempty(opts.nSteps), opts.nSteps = 4; end
if ~isfield(opts,'clipTol') || isempty(opts.clipTol), opts.clipTol = 0.05; end
if ~isfield(opts,'plateauFrac') || isempty(opts.plateauFrac), opts.plateauFrac = 0.25; end

axis = lower(string(opts.axis));

% ----------------------------
% OUTDIR + base saves
% ----------------------------
OUTDIR = fullfile(pwd,"test_results",char(test_id));
if ~exist(OUTDIR,"dir"), mkdir(OUTDIR); end
save(fullfile(OUTDIR,"out.mat"),"out");
save(fullfile(OUTDIR,"logsout.mat"),"logs");

getTS = @(name) local_getTS(logs, name);

% ----------------------------
% Signal names (EXACT)
% ----------------------------
switch axis
    case "pitch"
        rate_name      = "q[RatePitch]";
        rate_ref_name  = "q[RatePitch]_ref";
        rate_sat_name  = "q[RatePitch]_ref_saturate";
        ang_name       = "theta[Pitch]";
        ang_ref_name   = "theta_Pitch_ref";
        tau_name       = "d_w_att_tauPitch";
        tauS_name      = "d_w_att_tauPitch_S";
        pqr_idx        = 2;   % q
        rateLabel      = "q"; angLabel = "\theta"; tauLabel = "\tau_{pitch}";
        rateFallback   = 6;

    case "roll"
        rate_name      = "p[RateRoll]";
        rate_ref_name  = "p[RateRoll]_ref";
        rate_sat_name  = "p[RateRoll]_ref_saturate";
        ang_name       = "phi[Roll]";
        ang_ref_name   = "phi_Roll_ref";
        tau_name       = "d_w_att_tauRoll";
        tauS_name      = "d_w_att_tauRoll_S";
        pqr_idx        = 1;   % p
        rateLabel      = "p"; angLabel = "\phi"; tauLabel = "\tau_{roll}";
        rateFallback   = 6;

    case "yaw"
        % --- YOUR CONFIRMED YAW NAMES ---
        rate_name      = "r[RateYaw]";
        rate_ref_name  = "r[RateYaw]_ref";
        rate_sat_name  = "r[RateYaw]_ref_saturate";
        ang_name       = "psi[Yaw]";
        ang_ref_name   = "psi_Yaw_ref";
        tau_name       = "d_w_att_tauYaw";
        tauS_name      = "d_w_att_tauYaw_S";
        pqr_idx        = 3;   % r
        rateLabel      = "r"; angLabel = "\psi"; tauLabel = "\tau_{yaw}";
        rateFallback   = 3;

    otherwise
        error('opts.axis must be "pitch", "roll", or "yaw".');
end

% ----------------------------
% Rate limit from out.pqr_max
% ----------------------------
rate_max = rateFallback;
if isfield(out,'pqr_max') && ~isempty(out.pqr_max)
    v = double(out.pqr_max(:));
    if numel(v) >= pqr_idx, rate_max = v(pqr_idx); end
else
    % backward compat: old pitch field
    if axis=="pitch" && isfield(out,'qmax_pitch') && ~isempty(out.qmax_pitch)
        rate_max = double(out.qmax_pitch);
    end
end

% ----------------------------
% Load time series
% ----------------------------
rate_ts     = getTS(rate_name);
rate_ref_ts = getTS(rate_ref_name); %#ok<NASGU>
rate_sat_ts = getTS(rate_sat_name);

ang_ts      = getTS(ang_name);
ang_ref_ts  = getTS(ang_ref_name);

tau_ts      = getTS(tau_name);
tauS_ts     = getTS(tauS_name);

% ----------------------------
% Build ON windows (4 steps)
% ----------------------------
t0   = double(opts.t0);
Ton  = double(opts.Ton);
Toff = double(opts.Toff);
nS   = double(opts.nSteps);

tOn  = t0 + (0:nS-1)'*(Ton+Toff);
tOff = tOn + Ton;
edges = sort([tOn; tOff]);

% ----------------------------
% Per-step metrics
% ----------------------------
step = repmat(struct(), nS, 1);

tA = ang_ts.Time(:);      yA = ang_ts.Data(:);     rA = ang_ref_ts.Data(:);
tR = rate_sat_ts.Time(:); uR = rate_sat_ts.Data(:);
tT = tau_ts.Time(:);      uT = tau_ts.Data(:);     uTS = tauS_ts.Data(:);

for k = 1:nS
    idxA = (tA>=tOn(k)) & (tA<=tOff(k));
    idxR = (tR>=tOn(k)) & (tR<=tOff(k));
    idxT = (tT>=tOn(k)) & (tT<=tOff(k));

    tk = tA(idxA); yk = yA(idxA); rk = rA(idxA);
    [Tr, OS, Ts, ref_level] = local_step_metrics(tk, yk, rk, tOn(k), opts.plateauFrac);

    uk = uR(idxR);
    ratePeak = max(abs(uk));
    usagePct = 100 * ratePeak / max(1e-9, rate_max);

    clip_mask = abs(uk) >= (rate_max - opts.clipTol);
    clipPct = 100 * mean(clip_mask);

    tauk  = uT(idxT);
    tauSk = uTS(idxT);

    tauPeak   = max(abs(tauk));
    tauRMS    = rms(tauk);
    tauSatPct = 100 * mean(abs(tauSk - tauk) > 1e-9);

    step(k).k = k;
    step(k).t_on  = tOn(k);
    step(k).t_off = tOff(k);
    step(k).ref_level = ref_level;

    step(k).Tr_10_90_s = Tr;
    step(k).OS_pct     = OS;
    step(k).Ts_2pct_s_from_on = Ts;

    step(k).rate_ref_peak = ratePeak;
    step(k).rate_usagePct_peak = usagePct;
    step(k).rate_clipPct_pct   = clipPct;

    step(k).tauPeak = tauPeak;
    step(k).tauRMS  = tauRMS;
    step(k).tauSatPct_pct = tauSatPct;
end

% ----------------------------
% Summaries
% ----------------------------
Trs  = [step.Tr_10_90_s];
OSs  = [step.OS_pct];
Tss  = [step.Ts_2pct_s_from_on];
Use  = [step.rate_usagePct_peak];
Clip = [step.rate_clipPct_pct];
TauP = [step.tauPeak];
TauR = [step.tauRMS];
TauS = [step.tauSatPct_pct];
RatePk = [step.rate_ref_peak];

summary = struct( ...
    "Tr_mean_s", mean(Trs,'omitnan'), ...
    "Tr_worst_s", max(Trs,[],'omitnan'), ...
    "OS_mean_pct", mean(OSs,'omitnan'), ...
    "OS_worst_pct", max(OSs,[],'omitnan'), ...
    "Ts_mean_s", mean(Tss,'omitnan'), ...
    "Ts_worst_s", max(Tss,[],'omitnan'), ...
    "rateUsage_mean_pct", mean(Use,'omitnan'), ...
    "rateUsage_worst_pct", max(Use,[],'omitnan'), ...
    "rateClip_mean_pct", mean(Clip,'omitnan'), ...
    "rateClip_worst_pct", max(Clip,[],'omitnan'), ...
    "rate_ref_peak_abs", max(RatePk,[],'omitnan'), ...
    "tauPeak_worst", max(TauP,[],'omitnan'), ...
    "tauRMS_mean", mean(TauR,'omitnan'), ...
    "tauSat_mean_pct", mean(TauS,'omitnan'), ...
    "tauSat_worst_pct", max(TauS,[],'omitnan') ...
);

metrics = struct( ...
    "test_id", string(test_id), ...
    "axis", axis, ...
    "K_ang", out.K_ang, ...
    "rate_max_used", rate_max, ...
    "step", step, ...
    "summary", summary ...
);

save(fullfile(OUTDIR,"metrics.mat"),"metrics");

% ----------------------------
% LEGACY PRINT (flat, like before)
% ----------------------------
legacy = struct();
legacy.test_id = string(test_id);
legacy.axis = axis;
legacy.K_ang = out.K_ang;

% Use worst-case Tr/Ts/OS (conservative) to mimic single-window behavior
legacy.Tr_10_90_s = summary.Tr_worst_s;
legacy.OS_pct = summary.OS_worst_pct;
legacy.Ts_2pct_s_from_on = summary.Ts_worst_s;

legacy.rate_ref_peak = summary.rate_ref_peak_abs;
legacy.rate_usagePct_peak = summary.rateUsage_worst_pct;
legacy.rate_clipPct_pct = summary.rateClip_worst_pct;
legacy.rate_max_used = rate_max;

legacy.tauPeak = summary.tauPeak_worst;
legacy.tauRMS  = summary.tauRMS_mean;
legacy.tauSatPct_pct = summary.tauSat_worst_pct;

disp(legacy);   % <-- esto es lo que tú quieres ver rápido
% (y si quieres además el struct completo, descomenta la siguiente línea)
% disp(metrics);

% ----------------------------
% Figures
% ----------------------------
f1 = figure("Name", axis+"_angle");
plot(tA, rA, tA, yA); grid on;
xlabel("t [s]"); ylabel(angLabel+" [rad]");
legend(angLabel+"_{ref}",angLabel,"Location","best");
for i=1:numel(edges), xline(edges(i),'--'); end
savefig(f1, fullfile(OUTDIR, axis+"_angle.fig"));
saveas(f1, fullfile(OUTDIR, axis+"_angle.png"));

f2 = figure("Name", axis+"_rate");
plot(rate_sat_ts.Time, rate_sat_ts.Data(:), rate_ts.Time, rate_ts.Data(:)); grid on;
xlabel("t [s]"); ylabel(rateLabel+" [rad/s]");
legend(rateLabel+"_{ref,sat}",rateLabel,"Location","best");
for i=1:numel(edges), xline(edges(i),'--'); end
yline(+rate_max,':'); yline(-rate_max,':');
savefig(f2, fullfile(OUTDIR, axis+"_rate.fig"));
saveas(f2, fullfile(OUTDIR, axis+"_rate.png"));

f3 = figure("Name", axis+"_tau");
plot(tau_ts.Time, tau_ts.Data(:), tauS_ts.Time, tauS_ts.Data(:)); grid on;
xlabel("t [s]"); ylabel(tauLabel+" [N·m]");
legend("\tau","\tau_{sat}","Location","best");
for i=1:numel(edges), xline(edges(i),'--'); end
savefig(f3, fullfile(OUTDIR, axis+"_tau.fig"));
saveas(f3, fullfile(OUTDIR, axis+"_tau.png"));

end

% ===== helpers =====
function [Tr, OS, Ts, r_level] = local_step_metrics(t, y, r, t_on, plateauFrac)
Tr = NaN; OS = NaN; Ts = NaN; r_level = NaN;
if isempty(t) || numel(t)<5, return; end
N = numel(t);
k0 = max(1, floor((1-plateauFrac)*N));
r_level = mean(r(k0:end), 'omitnan');

y0 = y(1);
dy = r_level - y0;
if abs(dy) < 1e-9
    Tr = 0; OS = 0; Ts = 0; return;
end

y10 = y0 + 0.1*dy;
y90 = y0 + 0.9*dy;

if dy > 0
    i10 = find(y >= y10, 1,'first');
    i90 = find(y >= y90, 1,'first');
else
    i10 = find(y <= y10, 1,'first');
    i90 = find(y <= y90, 1,'first');
end
if ~isempty(i10) && ~isempty(i90)
    Tr = t(i90) - t(i10);
end

A = abs(r_level - y0);
A = max(A, 1e-3); % floor en rad (ajusta si quieres)

if dy > 0
    OS = max(0, (max(y) - r_level)/A * 100);
else
    OS = max(0, (r_level - min(y))/A * 100);
end

% --- Settling time (2%) "enter-and-stay" ---
band = 0.02 * max(1e-9, A);   % A = abs(r_level - y0) con tu floor

e = abs(y - r_level);

% opcional: ignora los primeros samples por el salto en t_on (evita falsos positivos)
% skipN = 1; e(1:skipN) = Inf;

inside = (e <= band);

Ts = NaN;
if any(inside)
    % buscamos el primer índice i tal que desde i hasta el final TODOS estén dentro
    inside_from_i = flipud(cumprod(flipud(double(inside)))) > 0;  % 1 si "todo dentro" desde i
    iSet = find(inside_from_i, 1, 'first');
    if ~isempty(iSet)
        Ts = t(iSet) - t_on;
    end
end
end

function ts = local_getTS(logs, name)
for k = 1:logs.numElements
    el = logs{k};
    if strcmp(string(el.Name), string(name))
        ts = el.Values;
        return;
    end
end
error('No encuentro "%s" en logsout', name);
end