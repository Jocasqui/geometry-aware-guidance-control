function [E, Ad, Bd] = linearize_implicit_RD(Fimplicit, Xdot0, X0, U0)
% Fimplicit: handle @(Xdot,X,U) -> f(X,U)-Xdot  (p.ej., @NonlinearModel2_RD_implicit)
% Xdot0: f(X0,U0)    X0: 9x1   U0: 4x1   (T en N)
%
% Devuelve jacobianos de F:
%   E  = ∂F/∂Xdot = -I
%   Ad = ∂F/∂X    =  ∂f/∂X
%   Bd = ∂F/∂U    =  ∂f/∂U
%
% Para el estado-espacio explícito: A = Ad;  B = Bd.

nX = numel(X0); 
nU = numel(U0);

E  = -eye(nX);              % exacto para F = f - Xdot
Ad = zeros(nX,nX);
Bd = zeros(nX,nU);

% Pasos relativos robustos
epsX = 1e-6; sX = 1e-6;
epsU = 1e-6; sU = 1e-6;

% ∂F/∂X = ∂f/∂X (diferencias centrales)
for j = 1:nX
    hx = epsX*max(abs(X0(j)), sX);
    dX = zeros(nX,1); dX(j) = hx;
    Fp = Fimplicit(Xdot0, X0 + dX, U0);
    Fm = Fimplicit(Xdot0, X0 - dX, U0);
    Ad(:,j) = (Fp - Fm) / (2*hx);
end

% ∂F/∂U = ∂f/∂U
for j = 1:nU
    hu = epsU*max(abs(U0(j)), sU);
    dU = zeros(nU,1); dU(j) = hu;
    Fp = Fimplicit(Xdot0, X0, U0 + dU);
    Fm = Fimplicit(Xdot0, X0, U0 - dU);
    Bd(:,j) = (Fp - Fm) / (2*hu);
end
end
