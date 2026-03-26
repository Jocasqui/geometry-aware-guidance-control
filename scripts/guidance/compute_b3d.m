function [b3d_I, tilt_rad, dbg] = compute_b3d(ax_d, ay_d, tilt_max, az_bias)
%#codegen
% compute_b3d  Desired thrust-direction unit vector b3d_I (in inertial frame).
%
% Inputs:
%   ax_d, ay_d : desired horizontal accelerations in inertial frame [m/s^2]
%   tilt_max   : max tilt angle [rad] (e.g. deg2rad(89))
%   az_bias    : positive vertical bias [m/s^2] (e.g. 9.81) to avoid b3d_z -> 0
%
% Outputs:
%   b3d_I      : 3x1 unit vector, desired +z_body expressed in inertial frame
%   tilt_rad   : achieved tilt angle [rad] after clamp
%   dbg        : struct with useful debug fields
%
% Notes:
%   - "simple + GA-friendly": b3d points along [ax; ay; az_bias]
%   - clamps tilt by enforcing b3d_z >= cos(tilt_max)

    % ---------- dbg PREINIT (codegen-safe, same fields everywhere)
    dbg = struct( ...
        'a',        zeros(3,1), ...
        'na',       0.0, ...
        'cmin',     0.0, ...
        'clamped',  false, ...
        'bz',       0.0, ...
        'tilt_rad', 0.0);

    % --- 1) build desired 3D accel vector
    a = [ax_d; ay_d; az_bias];
    dbg.a = a;

    % Guard: avoid zero norm
    na = norm(a);
    dbg.na = na;

    % cmin always defined
    cmin = cos(tilt_max);
    dbg.cmin = cmin;

    if na < 1e-12
        b3d_I = [0;0;1];
        tilt_rad = 0.0;

        dbg.clamped  = false;
        dbg.bz       = 1.0;
        dbg.tilt_rad = tilt_rad;
        return;
    end

    % Normalize
    b = a / na;

    % --- 2) clamp tilt by enforcing b_z >= cos(tilt_max)
    clamped = false;

    if b(3) < cmin
        clamped = true;

        bx = b(1); by = b(2);
        s  = hypot(bx, by);

        if s < 1e-12
            % no horizontal direction -> pure vertical
            b = [0; 0; 1];
        else
            % keep XY direction, set z=cmin
            s_des = sqrt(max(0.0, 1.0 - cmin^2));
            b(1:2) = (b(1:2) / s) * s_des;
            b(3)   = cmin;

            % renormalize (numerical safety)
            nb = norm(b);
            if nb > 1e-12
                b = b / nb;
            else
                b = [0;0;1];
            end
        end
    end

    b3d_I = b;

    % --- 3) report achieved tilt
    bz = max(-1.0, min(1.0, b3d_I(3)));
    tilt_rad = acos(bz);

    dbg.clamped  = clamped;
    dbg.bz       = bz;
    dbg.tilt_rad = tilt_rad;
end