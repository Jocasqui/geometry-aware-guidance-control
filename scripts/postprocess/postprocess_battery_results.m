function T = postprocess_battery_results(matfile, outdir)
% Post-proceso de battery_results.mat:
% - genera tabla de métricas (CSV)
% - exporta PNG por caso
%
% Uso:
%   T = postprocess_battery_results('battery_results.mat','battery_png');

if nargin<1 || isempty(matfile), matfile = 'battery_results.mat'; end
if nargin<2 || isempty(outdir),  outdir  = 'battery_png'; end
if ~exist(outdir,'dir'), mkdir(outdir); end

S = load(matfile);   % espera S.out.batch(i).log.<signals>
B = S.out.batch;

deg = pi/180;
names = strings(numel(B),1);

% helper: settling time a banda (relativa a y0) con hold
settle_time = @(t,y,band,holdT) local_settle_time(t,y,band,holdT);

rows = [];
for i=1:numel(B)
    bi = B(i);
    names(i) = string(bi.name);

    % --- logs (ya vienen "flat")
   % --- localizar logsout (según cómo se guardó)
logs = [];
if isfield(bi,'logsout') && ~isempty(bi.logsout)
    logs = bi.logsout;
elseif isfield(bi,'simOut') && isprop(bi.simOut,'logsout') && ~isempty(bi.simOut.logsout)
    logs = bi.simOut.logsout;
else
    error('Caso "%s": no encuentro logsout (ni en out.batch(i).logsout ni en simOut.logsout).', bi.name);
end

% helper para extraer señal por nombre (usa exactamente tus nombres logueados)
getSig = @(name) logs.getElement(name).Values;

phi_ts   = getSig('phi[Roll]');
theta_ts = getSig('theta[Pitch]');
psi_ts   = getSig('psi[Yaw]');
p_ts     = getSig('p[RateRoll]');
q_ts     = getSig('q[RatePitch]');
r_ts     = getSig('r[RateYaw]');
u_ts     = getSig('u_cmd_sat');
tau_ts   = getSig('tau_LQR');

t_phi = phi_ts.Time;     phi   = phi_ts.Data;
theta = theta_ts.Data;   psi   = psi_ts.Data;
p     = p_ts.Data;       q     = q_ts.Data;     r = r_ts.Data;
u_cmd = u_ts.Data;       tau   = tau_ts.Data;


      % métricas principales (bandas 5% y 2%)
    m = struct();
    m.case = names(i);

    m.phi_t5 = settle_time(t_phi,phi,0.05,0.05);
    m.th_t5  = settle_time(t_phi,theta,0.05,0.05);
    m.psi_t5 = settle_time(t_phi,psi,0.05,0.05);

    m.phi_t2 = settle_time(t_phi,phi,0.02,0.05);
    m.th_t2  = settle_time(t_phi,theta,0.02,0.05);
    m.psi_t2 = settle_time(t_phi,psi,0.02,0.05);

    m.p_t5   = settle_time(t_phi,p,0.05,0.05);
    m.q_t5   = settle_time(t_phi,q,0.05,0.05);
    m.r_t5   = settle_time(t_phi,r,0.05,0.05);

    m.phi_peak = max(abs(phi));
    m.th_peak  = max(abs(theta));
    m.psi_peak = max(abs(psi));
    m.p_peak   = max(abs(p));
    m.q_peak   = max(abs(q));
    m.r_peak   = max(abs(r));

    m.u_min = min(u_cmd); m.u_max = max(u_cmd);
    m.u_sat_frac = mean(u_cmd<=0+1e-6 | u_cmd>=1-1e-6);

    % tabla
    rows = [rows; struct2table(m)];

    % --- figura por caso
    f = figure('Visible','off'); %#ok<NASGU>
    tiledlayout(3,1,'Padding','compact','TileSpacing','compact');

    nexttile; plot(t_phi, phi/deg, t_phi, theta/deg, t_phi, psi/deg);
    grid on; ylabel('Angles [deg]'); title(char(names(i)));
    legend('phi','theta','psi','Location','best');

    nexttile; plot(t_phi, p/deg, t_phi, q/deg, t_phi, r/deg);
    grid on; ylabel('Rates [deg/s]');
    legend('p','q','r','Location','best');

    nexttile; plot(t_phi, u_cmd);
    grid on; ylabel('u\_cmd\_sat'); xlabel('t [s]');

    exportgraphics(gcf, fullfile(outdir, sprintf('%02d_%s.png', i, sanitize(names(i)))), 'Resolution', 150);
    close(gcf);
end

T = rows;
writetable(T, fullfile(outdir,'battery_summary.csv'));

fprintf('OK: PNGs en "%s" y resumen en battery_summary.csv\n', outdir);

end

% ------- helpers -------
function [t,y] = local_ts(ts)
t = ts.t(:);
y = ts.y;
if isvector(y), y = y(:); end
end

function ts = local_settle_time(t,y,band,holdT)
y0 = y(1,:);
% tol por canal
tol = band .* abs(y0);
tol(tol<1e-4) = 1e-4;

dt = median(diff(t));
N  = max(1, round(holdT/max(dt,eps)));

absY = abs(y);
within = true(size(t));
for k=1:size(y,2)
    within = within & (absY(:,k) <= tol(k));
end

ts = NaN;
for i=1:(numel(t)-N)
    if within(i) && all(within(i:i+N))
        ts = t(i);
        return;
    end
end
end

function s = sanitize(str)
s = regexprep(char(str),'[^a-zA-Z0-9_\-]','_');
end
