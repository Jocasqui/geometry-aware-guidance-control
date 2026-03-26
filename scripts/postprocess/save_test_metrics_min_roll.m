function metrics = save_test_metrics_min_roll(out, logs, test_id, opts)
% save_test_metrics_min_roll(out, logs, test_id, opts)
% Roll-only metrics for 4-step test (+ - + -) using ay_d -> phi_ref.
%
% Required logs signal names (as you confirmed):
%   p:           "p[RateRoll]"
%   p_ref:       "p[RateRoll]_ref"
%   p_ref_sat:   "p[RateRoll]_ref_saturate"
%   phi:         "phi[Roll]"
%   phi_ref:     "phi_Roll_ref"
%   tauRoll:     "d_w_att_tauRoll"
%   tauRoll_S:   "d_w_att_tauRoll_S"

if nargin < 4 || isempty(opts), opts = struct(); end
if ~isfield(opts,'t0')   || isempty(opts.t0),   opts.t0   = 1.0; end
if ~isfield(opts,'Ton')  || isempty(opts.Ton),  opts.Ton  = 0.8; end
if ~isfield(opts,'Toff') || isempty(opts.Toff), opts.Toff = 1.2; end
if ~isfield(opts,'nSteps') || isempty(opts.nSteps), opts.nSteps = 4; end
if ~isfield(opts,'clipTol') || isempty(opts.clipTol), opts.clipTol = 0.05; end
if ~isfield(opts,'plateauFrac') || isempty(opts.plateauFrac), opts.plateauFrac = 0.25; end

% rate limit from out.pqr_max(1) (p)
pmax = 6;
if isfield(out,'pqr_max') && ~isempty(out.pqr_max)
    v = double(out.pqr_max(:));
    if numel(v) >= 1, pmax = v(1); end
end

OUTDIR = fullfile(pwd,"test_results",char(test_id));
if ~exist(OUTDIR,"dir"), mkdir(OUTDIR); end
save(fullfile(OUTDIR,"out.mat"),"out");
save(fullfile(OUTDIR,"logsout.mat"),"logs");

getTS = @(name) local_getTS(logs, name);

% --- signals (your real names) ---
p         = getTS("p[RateRoll]");
p_ref     = getTS("p[RateRoll]_ref");
p_ref_sat = getTS("p[RateRoll]_ref_saturate");

phi     = getTS("phi[Roll]");
phi_ref = getTS("phi_Roll_ref");

tauRoll   = getTS("d_w_att_tauRoll");
tauRoll_S = getTS("d_w_att_tauRoll_S");

% --- ON windows for 4 steps ---
t0   = double(opts.t0);
Ton  = double(opts.Ton);
Toff = double(opts.Toff);
nS   = double(opts.nSteps);

tOn  = t0 + (0:nS-1)'*(Ton+Toff);
tOff = tOn + Ton;
edges = sort([tOn; tOff]);

% --- per-step metrics ---
step = repmat(struct(), nS, 1);

tA = phi.Time(:);      yA = phi.Data(:);     rA = phi_ref.Data(:);
tR = p_ref_sat.Time(:);uR = p_ref_sat.Data(:);
tT = tauRoll.Time(:);  uT = tauRoll.Data(:); uTS = tauRoll_S.Data(:);

for k = 1:nS
    idxA = (tA>=tOn(k)) & (tA<=tOff(k));
    idxR = (tR>=tOn(k)) & (tR<=tOff(k));
    idxT = (tT>=tOn(k)) & (tT<=tOff(k));

    tk = tA(idxA); yk = yA(idxA); rk = rA(idxA);
    [Tr, OS, Ts, r_level] = local_step_metrics(tk, yk, rk, tOn(k), opts.plateauFrac);

    uk = uR(idxR);
    pPeak = max(abs(uk));
    pUsagePct_peak = 100 * pPeak / max(1e-9, pmax);

    clip_mask = abs(uk) >= (pmax - opts.clipTol);
    pClipPct = 100 * mean(clip_mask);

    tauk  = uT(idxT);
    tauSk = uTS(idxT);

    tauPeak   = max(abs(tauk));
    tauRMS    = rms(tauk);
    tauSatPct = 100 * mean(abs(tauSk - tauk) > 1e-9);

    step(k).k = k;
    step(k).t_on = tOn(k);
    step(k).t_off = tOff(k);
    step(k).phi_ref_level = r_level;

    step(k).Tr_10_90_s = Tr;
    step(k).OS_pct = OS;
    step(k).Ts_2pct_s_from_on = Ts;

    step(k).pref_peak = pPeak;
    step(k).pref_usagePct_peak = pUsagePct_peak;
    step(k).pref_clipPct_pct = pClipPct;

    step(k).tauPeak = tauPeak;
    step(k).tauRMS  = tauRMS;
    step(k).tauSatPct_pct = tauSatPct;
end

% summaries
Trs  = [step.Tr_10_90_s];
OSs  = [step.OS_pct];
Tss  = [step.Ts_2pct_s_from_on];
Use  = [step.pref_usagePct_peak];
Clip = [step.pref_clipPct_pct];
TauP = [step.tauPeak];
TauR = [step.tauRMS];
TauS = [step.tauSatPct_pct];

metrics = struct( ...
    "test_id", string(test_id), ...
    "axis", "roll", ...
    "K_ang", out.K_ang, ...
    "pmax_roll_used", pmax, ...
    "step", step, ...
    "summary", struct( ...
        "Tr_mean_s", mean(Trs,'omitnan'), ...
        "Tr_worst_s", max(Trs,[],'omitnan'), ...
        "OS_mean_pct", mean(OSs,'omitnan'), ...
        "OS_worst_pct", max(OSs,[],'omitnan'), ...
        "Ts_mean_s", mean(Tss,'omitnan'), ...
        "Ts_worst_s", max(Tss,[],'omitnan'), ...
        "prefUsage_mean_pct", mean(Use,'omitnan'), ...
        "prefUsage_worst_pct", max(Use,[],'omitnan'), ...
        "prefClip_mean_pct", mean(Clip,'omitnan'), ...
        "prefClip_worst_pct", max(Clip,[],'omitnan'), ...
        "tauPeak_worst", max(TauP,[],'omitnan'), ...
        "tauRMS_mean", mean(TauR,'omitnan'), ...
        "tauSat_mean_pct", mean(TauS,'omitnan'), ...
        "tauSat_worst_pct", max(TauS,[],'omitnan') ...
    ) ...
);

save(fullfile(OUTDIR,"metrics.mat"),"metrics");
disp(metrics);

% --- figures (coherent) ---
f1 = figure("Name","phi");
plot(tA, rA, tA, yA); grid on;
xlabel("t [s]"); ylabel("\phi [rad]");
legend("\phi_{ref}","\phi","Location","best");
for i=1:numel(edges), xline(edges(i),'--'); end
savefig(f1, fullfile(OUTDIR,"phi.fig"));
saveas(f1, fullfile(OUTDIR,"phi.png"));

f2 = figure("Name","p");
plot(p_ref_sat.Time, p_ref_sat.Data(:), p.Time, p.Data(:)); grid on;
xlabel("t [s]"); ylabel("p [rad/s]");
legend("p_{ref,sat}","p","Location","best");
for i=1:numel(edges), xline(edges(i),'--'); end
yline(+pmax,':'); yline(-pmax,':');
savefig(f2, fullfile(OUTDIR,"p.fig"));
saveas(f2, fullfile(OUTDIR,"p.png"));

f3 = figure("Name","tauRoll");
plot(tauRoll.Time, tauRoll.Data(:), tauRoll_S.Time, tauRoll_S.Data(:)); grid on;
xlabel("t [s]"); ylabel("\tau_{roll} [N·m]");
legend("\tau","\tau_{sat}","Location","best");
for i=1:numel(edges), xline(edges(i),'--'); end
savefig(f3, fullfile(OUTDIR,"tauRoll.fig"));
saveas(f3, fullfile(OUTDIR,"tauRoll.png"));
end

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

if dy > 0
    OS = max(0, (max(y)-r_level)/max(1e-9,abs(r_level))*100);
else
    OS = max(0, (r_level-min(y))/max(1e-9,abs(r_level))*100);
end

band = 0.02*max(1e-9,abs(r_level));
iSet = find(abs(y - r_level) <= band, 1, 'first');
if ~isempty(iSet)
    Ts = t(iSet) - t_on;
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