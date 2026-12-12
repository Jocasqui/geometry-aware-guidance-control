function [E, Ad, Bd] = linearize_implicit_RD(Fimplicit, Xdot0, X0, U0)
% Fimplicit = f(X,U)-Xdot. E=-I by this contract.
% Central difference scale eps^(1/3) avoids the former 1e-12 state step at hover.
nX=numel(X0); nU=numel(U0);
E=-eye(nX); Ad=zeros(nX,nX); Bd=zeros(nX,nU);
for j=1:nX
    hx=eps^(1/3)*max(1,abs(X0(j)));
    dX=zeros(nX,1); dX(j)=hx;
    Ad(:,j)=(Fimplicit(Xdot0,X0+dX,U0)-Fimplicit(Xdot0,X0-dX,U0))/(2*hx);
end
for j=1:nU
    hu=eps^(1/3)*max(1,abs(U0(j)));
    dU=zeros(nU,1); dU(j)=hu;
    Bd(:,j)=(Fimplicit(Xdot0,X0,U0+dU)-Fimplicit(Xdot0,X0,U0-dU))/(2*hu);
end
assert(all(isfinite([Ad(:);Bd(:)])),'Non-finite linearisation');
end
