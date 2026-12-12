function [P,G,why] = ga_geometry(x,P0,c)
% Explicit CoM-relative geometry; +X forward, +Z up. SI, angles in degrees.
% x = [front_length rear_length front_included_angle rear_included_angle L W H].
% Inertia bounds follow the named roll/pitch/yaw axes in paper Table 1;
% the paper drawing has +Y forward: CAD exports require a frame transform.
% No automatic correction; an infeasible individual returns empty P.
P=[]; G=struct(); why="";
x=double(x(:).');
if numel(x)~=7 || any(~isfinite(x)) || any(x<c.lb) || any(x>c.ub)
    why="DESIGN_BOUNDS"; return
end
a=x(1); b=x(2); aa=deg2rad(x(3)/2); bb=deg2rad(x(4)/2);
L=x(5); W=x(6); H=x(7);
r=[a*cos(aa),a*sin(aa),0; a*cos(aa),-a*sin(aa),0; ...
   -b*cos(bb),-b*sin(bb),0; -b*cos(bb),b*sin(bb),0].';
% Candidate numbering is M1 front +Y, M2 front -Y, M3 rear -Y, M4 rear +Y.
% The session explicitly checks/reorders the baseline's physical motor indexing.
mr=c.motorMass; mc=c.centralMass; ma=c.armDensity*vecnorm(r,2,1);
rc=-(mr*sum(r,2)+r*ma(:)/2)/mc;
m=mc+4*mr+sum(ma);
J=mc/12*diag([W^2+H^2,L^2+H^2,L^2+W^2])+mc*shift(rc);
for i=1:4
    J=J+(mr+ma(i)/3)*shift(r(:,i));
end
d=[];
for i=1:4
    for j=i+1:4, d(end+1)=norm(r(:,i)-r(:,j)); end %#ok<AGROW>
end
G=struct('x',x,'motor_xyz_m',r.','central_cg_m',rc.', ...
    'mass_kg',m,'inertia_kgm2',J,'min_motor_distance_m',min(d), ...
    'max_motor_distance_m',max(d),'motor_order','front+Y,front-Y,rear-Y,rear+Y', ...
    'mass_model',c.massModelLabel,'prop_diameter_m',c.propDiameter);
if m<.260 || m>.330 || min(d)<c.propDiameter+c.propClearance || max(d)>.330
    why="MASS_OR_ROTOR_CLEARANCE"; return
end
I=diag(J);
if any(I<c.Ilo(:)*(1+c.inertiaMargin)) || any(I>c.Ihi(:)*(1-c.inertiaMargin)) ...
        || min(eig(J))<=0 || trace(J)<2*max(eig(J))-1e-12
    why="INERTIA"; return
end
if abs(rc(1))>L/4, why="CENTRAL_PACKAGE_CG"; return; end
for i=1:4
    q=max(abs(r(1:2,i)-rc(1:2))-[L;W]/2,0);
    if norm(q)<c.propDiameter/2+.001, why="PACKAGE_CLEARANCE"; return; end
end
% Permutation maps the candidate's canonical motor indices to actual model channels.
ix=c.motorPermutation(:);
assert(isequal(sort(ix),(1:4).'),'Invalid motor permutation');
assert(isequal(size(P0.J),[3,3]) && P0.kM>0 && P0.g>0);
spins=P0.spins(:); assert(all(abs(spins)==1));
ss=spins(ix);
assert(ss(1)==ss(3) && ss(2)==ss(4) && ss(1)==-ss(2), ...
    'Baseline spin pattern incompatible with candidate motor ordering');
rr=zeros(3,4); rr(:,ix)=r;
Q=struct('m',m,'g',P0.g,'J',J,'kM',P0.kM,'spins',spins, ...
    'Dv',P0.Dv,'Domega',P0.Domega,'r_cm',zeros(3,1), ...
    'r1',rr(:,1),'r2',rr(:,2),'r3',rr(:,3),'r4',rr(:,4));
Q.M=[ones(1,4);rr(2,:);-rr(1,:);Q.kM*spins.'];
% Dimensionless rank check: normalize wrench rows before conditioning.
scale=vecnorm(Q.M,2,2);
if any(scale<=0), why="SINGULAR_MIXER"; return; end
Mn=Q.M./scale; Q.rankM=rank(Mn); Q.condM=cond(Mn);
if Q.rankM~=4 || Q.condM>c.maxMixerCondition
    why="SINGULAR_MIXER"; return
end
Q.T_max=P0.T_max(:);
th=Q.M\[m*Q.g;0;0;0];
if any(~isfinite(th)) || any(th<.05) || any(th>c.hoverReserve*Q.T_max)
    why="HOVER_RESERVE"; return
end
Q.T_hover=th;
Q.T_max_nominal=Q.T_max;
Q.w_max=abs(Q.M)*Q.T_max; % componentwise outer bounds, not a simultaneous wrench polytope
Q.tau_max=Q.w_max(2:4); Q.Ttot_max=Q.w_max(1);
G.hover_N=th.'; G.model_motor_xyz_m=rr.'; G.model_spins=spins.';
P=Q;
end
function S=shift(r)
S=(r.'*r)*eye(3)-r*r.';
end
