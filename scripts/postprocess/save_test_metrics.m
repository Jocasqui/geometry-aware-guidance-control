function metrics = save_test_metrics_min(out, test_id, outdir_root)
% save_test_metrics(out, test_id, outdir_root)
% - Compatible con tu acceso: out.simOut.logsout{...}.Values
% - Guarda: out.mat, logsout.mat, metrics.mat + figs (.fig/.png)

if nargin < 3 || isempty(outdir_root)
    outdir_root = fullfile(pwd, "test_results");
end
OUTDIR = fullfile(outdir_root, char(test_id));
if ~exist(OUTDIR,"dir"), mkdir(OUTDIR); end

% ---- save out ----
save(fullfile(OUTDIR,"out.mat"),"out");

% ---- get logsout (tu forma) ----
if ~isfield(out,'simOut') || ~isfield(out.simOut,'logsout')
    error('No encuentro out.simOut.logsout. Asegura que Signal Logging está activo.');
end
logs = out.simOut.logsout;
save(fullfile(OUTDIR,"logsout.mat"),"logs");

% ---- helper: find element by name using logsout{i}.Name ----
getTS = @(name) local_getTS_byName(logs, name);

% ---- signal names (los tuyos) ----
q         = getTS("q[RatePitch]");
q_ref     = getTS("q[RatePitch]_ref");
q_ref_sat = getTS("q[RatePitch]_ref_saturate");

theta     = getTS("theta[Pitch]");
theta_ref = getTS("theta_Pitch_ref");

tauPitch   = getTS("d_w_att_tauPitch");
tauPitch_S = getTS("d_w_att_tauPitch_S");

% ---- window ON (ajusta si tus steps cambian) ----
t_on0 = 1.0;
t_on1 = 4.0;

% ---- metrics ----
t = theta.Time(:);
y = theta.Data(:);
r = theta_ref.Data(:);

idx = (t>=t_on0) & (t<=t_on1);
t2 = t(idx); y2 = y(idx); r2 = r(idx);

r_level = max(r2);     % nivel de referencia durante ON
y0 = y2(1);

% rise 10-90%
y10 = y0 + 0.1*(r_level - y0);
y90 = y0 + 0.9*(r_level - y0);
i10 = find(y2 >= y10,1,'first');
i90 = find(y2 >= y90,1,'first');
Tr = NaN;
if ~isempty(i10) && ~isempty(i90), Tr = t2(i90) - t2(i10); end

% overshoot %
OS = max(0, (max(y2)-r_level)/max(1e-9,abs(r_level))*100);

% settling 2% (dentro de ON, relativo a r_level)
band = 0.02*abs(r_level);
Ts = NaN;
iSet = find(abs(y2 - r_level) <= band,1,'first');
if ~isempty(iSet), Ts = t2(iSet) - t_on0; end

% qref saturation percent vs qmax=6 rad/s
qmax = 6;
tt = q_ref_sat.Time(:);
u  = q_ref_sat.Data(:);
idxq = (tt>=t_on0) & (tt<=t_on1);
u2 = u(idxq);
satPct = 100*mean(abs(u2) >= 0.995*qmax);

% tau metrics
tau = tauPitch.Data(:);
tauS = tauPitch_S.Data(:);
tau2 = tau(idx);
tauS2 = tauS(idx);

tauPeak = max(abs(tau2));
tauRMS  = rms(tau2);
tauSatPct = 100*mean(abs(tauS2 - tau2) > 1e-9);

metrics = struct( ...
    "test_id", test_id, ...
    "K_ang", out.K_ang, ...
    "Tr_10_90_s", Tr, ...
    "OS_pct", OS, ...
    "Ts_2pct_s_from_on", Ts, ...
    "qref_satPct_pct", satPct, ...
    "tauPeak", tauPeak, ...
    "tauRMS", tauRMS, ...
    "tauSatPct_pct", tauSatPct ...
);
save(fullfile(OUTDIR,"metrics.mat"),"metrics");

% ---- figs ----
f1 = figure("Name","Theta tracking");
plot(t, r, t, y); grid on;
xlabel("t [s]"); ylabel("\theta [rad]");
legend("\theta_{ref}","\theta","Location","best");
xline(t_on0,'--'); xline(t_on1,'--');
savefig(f1, fullfile(OUTDIR,"theta_tracking.fig"));
saveas(f1, fullfile(OUTDIR,"theta_tracking.png"));

f2 = figure("Name","q tracking");
plot(q_ref_sat.Time, q_ref_sat.Data, q.Time, q.Data); grid on;
xlabel("t [s]"); ylabel("q [rad/s]");
legend("q_{ref,sat}","q","Location","best");
xline(t_on0,'--'); xline(t_on1,'--');
savefig(f2, fullfile(OUTDIR,"q_tracking.fig"));
saveas(f2, fullfile(OUTDIR,"q_tracking.png"));

f3 = figure("Name","tauPitch");
plot(tauPitch.Time, tauPitch.Data, tauPitch_S.Time, tauPitch_S.Data); grid on;
xlabel("t [s]"); ylabel("\tau_{pitch} [N·m]");
legend("\tau","\tau_{sat}","Location","best");
xline(t_on0,'--'); xline(t_on1,'--');
savefig(f3, fullfile(OUTDIR,"tauPitch.fig"));
saveas(f3, fullfile(OUTDIR,"tauPitch.png"));

disp("=== Saved " + string(test_id) + " ===");
disp(metrics);

end

function ts = local_getTS_byName(logs, name)
% logs is Simulink.SimulationData.Dataset (indexable with {})
for k = 1:logs.numElements
    el = logs{k};
    if strcmp(string(el.Name), string(name))
        ts = el.Values;
        return;
    end
end
error('No encuentro la señal "%s" en logsout. Revisa el nombre exacto.', name);
end