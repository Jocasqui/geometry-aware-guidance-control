function S=ga_prepare(P,c,policy)
% Local hover trim and implicit linearisation using the original repository core.
% policy omitted: design reference weights; supplied: freeze Q/R or K.
if nargin<3, policy=[]; end
T=P.M\[P.m*P.g;0;0;0]; X=zeros(9,1);
assert(all(T>=0) && all(T<=P.T_max(:)),'Infeasible hover');
f=@(x,u) NonlinearModel2_core(x,u,P);
xd=f(X,T); assert(norm(xd,inf)<1e-8,'Trim residual');
[E,A,B]=linearize_implicit_RD(@(dx,x,u) f(x,u)-dx,xd,X,T);
assert(all(isfinite([A(:);B(:)])) && norm(E+eye(9),'fro')<1e-12);
% Independent analytic derivatives at hover, not another unstable FD step.
Bref=zeros(9,4); Bref(3,:)=1/P.m; Bref(4:6,:)=P.J\P.M(2:4,:);
assert(norm(B-Bref,'fro')/max(1,norm(Bref,'fro'))<1e-5,'B mismatch');
Bw=B/P.M; Ar=A(4:6,4:6); Br=Bw(4:6,2:4);
Aa=A(7:9,7:9); Ba=A(7:9,4:6);
if isempty(policy)
    % Bryson normalisation established once on the reference vehicle.
    % Single-axis +/- reachable moment about the hover operating point.
    D=P.M\[zeros(1,3);eye(3)]; tau=zeros(3,1);
    for j=1:3
        d=D(:,j); nz=abs(d)>1e-12;
        tau(j)=min(min(T(nz),P.T_max(nz)-T(nz))./abs(d(nz)));
    end
    assert(all(tau>0),'No bidirectional torque reserve');
    tau=min(max(tau,[.05;.05;.02]),[.30;.30;.12]);
    policy=struct('Qr',c.Qrate,'Rr',diag(c.Rscale./tau.^2), ...
        'Qa',c.Qang,'Ra',c.Rang,'mode',c.controllerPolicy);
    policy.Kr=lqr(Ar,Br,policy.Qr,policy.Rr);
    policy.Ka=lqr(Aa,Ba,policy.Qa,policy.Ra);
end
if policy.mode=="FIXED_WEIGHTS"
    Kr=lqr(Ar,Br,policy.Qr,policy.Rr); Ka=lqr(Aa,Ba,policy.Qa,policy.Ra);
elseif policy.mode=="FIXED_GAINS"
    Kr=policy.Kr; Ka=policy.Ka;
else
    error('Unknown controller policy');
end
% Include the common first-order identified actuator lag in the small-signal
% attitude/rate cascade. Separate inner/outer stability is not sufficient.
tp=c.actuatorTau; assert(isscalar(tp)&&isfinite(tp)&&tp>0);
Z=zeros(3); I=eye(3);
Acl=[Ar,Z,Br; Ba,Aa,Z; -Kr/tp,-Kr*Ka/tp,-I/tp];
poles=eig(Acl); damp=-real(poles)./max(abs(poles),eps);
S=struct('X',X,'T',T,'A',A,'B',B,'E',E,'Kr',Kr,'Ka',Ka,'policy',policy, ...
    'stable',all(real(poles)<0),'actuatorCascadePoles',poles, ...
    'minimumDamping',min(damp),'trimResidual',norm(xd,inf));
end
