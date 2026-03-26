function cfg = make_cfg_min(mode)
if nargin < 1 || isempty(mode), mode = "near"; end
mode = string(mode);

cfg = struct();
cfg.UseTauTest = uint8(1);
cfg.DeltaX0    = zeros(9,1);

% ---- INNER (congelado) ----
cfg.lqr_rate = struct();
cfg.lqr_rate.Rscale     = [1; 6; 80];
cfg.lqr_rate.RhardMult  = 1.0;
cfg.lqr_rate.Rmult      = 1.0;
cfg.lqr_rate.YawLessAgg = 1.0;

% ---- OUTER (congelado) ----
cfg.lqr_ang = struct();
cfg.lqr_ang.Q          = [60 60 0.4];
cfg.lqr_ang.R          = [1 1 1];
cfg.lqr_ang.Rmult      = 2.0;
cfg.lqr_ang.YawLessAgg = 0.01;

% ---- pqr limits ----
switch lower(mode)
    case "baseline"
        cfg.pqr_max = [6; 6; 3];
    case "near"
        cfg.pqr_max = [8; 8; 4];
    otherwise
        error('make_cfg_min: mode must be "baseline" or "near".');
end
end