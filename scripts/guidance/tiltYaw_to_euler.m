function [ang_ref, Rd, dbg] = tiltYaw_to_euler(b3d_I, psi_d)
% tiltYaw_to_euler  Build desired attitude from thrust-direction b3d_I and yaw psi_d.
%------------------
% Inputs:
%   b3d_I : 3x1 unit vector (desired +z_body expressed in inertial frame)
%   psi_d : desired yaw [rad]
%
% Outputs:
%   ang_ref : [phi; theta; psi] in ZYX convention (roll, pitch, yaw) [rad]
%   Rd      : 3x3 desired rotation matrix (body->inertial)
%   dbg     : debug struct
%
% Convention -> terms:
%   I build Rd = [b1d b2d b3d] where columns are body axes expressed in inertial.
%   b3d = desired thrust direction.
%   b1c = "yaw heading" reference in inertial plane.
%
% Robust near 90deg tilt: if cross product degenerates, I pick a fallback.

    % Normalize b3d just in case (evitarlo)
    nb3 = norm(b3d_I);
    if nb3 < 1e-12
        b3d = [0;0;1];
    else
        b3d = b3d_I / nb3;
    end

    % Heading reference (inertial x-y plane)
    b1c = [cos(psi_d); sin(psi_d); 0];

    % b2d = normalize( b3d x b1c )
    b2d = cross(b3d, b1c);
    nb2 = norm(b2d);

    if nb2 < 1e-12
        % Degenerate: b3d nearly aligned with b1c (rare but possible).
        % Choose a fallback heading axis not parallel to b3d.
        % Try inertial x, else inertial y.
        e1 = [1;0;0]; e2 = [0;1;0];
        b2d = cross(b3d, e1);
        if norm(b2d) < 1e-12
            b2d = cross(b3d, e2);
        end
        nb2 = norm(b2d);
    end
    b2d = b2d / nb2;

    % b1d = b2d x b3d
    b1d = cross(b2d, b3d);

    % Rotation matrix (body->inertial)
    Rd = [b1d, b2d, b3d];

    % Convert Rd to ZYX Euler: R = Rz(psi)*Ry(theta)*Rx(phi)
    % theta = asin(-R(3,1)) or atan2(-R(3,1), sqrt(R(1,1)^2+R(2,1)^2))
    theta = atan2(-Rd(3,1), sqrt(Rd(1,1)^2 + Rd(2,1)^2));
    phi   = atan2( Rd(3,2), Rd(3,3));
    psi   = atan2( Rd(2,1), Rd(1,1));

    ang_ref = [phi; theta; psi];

    dbg = struct();
    dbg.b3d = b3d;
    dbg.b1c = b1c;
    dbg.b1d = b1d;
    dbg.b2d = b2d;
    dbg.nb2 = nb2;
end