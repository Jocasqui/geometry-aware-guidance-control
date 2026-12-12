function out = estimate_collective_thrust(t,p,att,cfg)
% Offline Vicon inverse dynamics. Base MATLAB; no toolbox needed.
% t [s], p [declared units], att = Nx4 [w x y z] active object->Vicon
% or Nx3 [roll pitch yaw] for active ZYX. See README for conventions.
% No actuator commands inferred; no clipping or peak-as-ceiling assumption.
t=double(t(:)); p=double(p); att=double(att); n=numel(t);
assert(n>=3 && all(isfinite(t)) && all(diff(t)>0), ...
    'Time must be finite, strictly increasing in seconds; no duplicates.');
assert(isequal(size(p),[n 3]) && size(att,1)==n,'Input lengths/shapes disagree.');
required={'massKg','positionScale','attitudeFormat','R_WV','R_OB','r_OC_B','thrustAxisB'};
for j=1:numel(required), assert(isfield(cfg,required{j}),['Missing cfg.' required{j}]); end
assert(isscalar(cfg.massKg)&&isfinite(cfg.massKg)&&cfg.massKg>0,'Invalid mass.');
assert(isscalar(cfg.positionScale)&&isfinite(cfg.positionScale)&&cfg.positionScale>0,'Invalid position scale.');
checkrot(cfg.R_WV); checkrot(cfg.R_OB);
r=double(cfg.r_OC_B(:)); b=double(cfg.thrustAxisB(:));
assert(numel(r)==3&&all(isfinite(r)),'Invalid lever arm.');
assert(numel(b)==3&&all(isfinite(b))&&abs(norm(b)-1)<1e-8,'Thrust axis must be unit length.');
cfg=def(cfg,'gW',[0;0;-9.80665]); cfg.gW=double(cfg.gW(:));
assert(numel(cfg.gW)==3&&all(isfinite(cfg.gW))&&norm(cfg.gW)>0,'Invalid gravity.');
cfg=def(cfg,'positionWindowS',0.16); cfg=def(cfg,'positionOrder',4);
cfg=def(cfg,'attitudeWindowS',0.06); cfg=def(cfg,'attitudeOrder',2);
cfg=def(cfg,'minFitSamples',9); cfg=def(cfg,'attitudeMinSamples',5);
cfg=def(cfg,'maxGapS',2.5*median(diff(t))); cfg=def(cfg,'sampleValid',true(n,1));
assert(isscalar(cfg.maxGapS)&&isfinite(cfg.maxGapS)&&cfg.maxGapS>0,'Invalid max gap.');
assert(isscalar(cfg.positionWindowS)&&isfinite(cfg.positionWindowS)&&cfg.positionWindowS>0,'Invalid position window.');
assert(isscalar(cfg.attitudeWindowS)&&isfinite(cfg.attitudeWindowS)&&cfg.attitudeWindowS>=0,'Invalid attitude window.');
assert(isint(cfg.positionOrder)&&cfg.positionOrder>=2&&isint(cfg.attitudeOrder)&&cfg.attitudeOrder>=0,'Invalid polynomial order.');
assert(isint(cfg.minFitSamples)&&cfg.minFitSamples>=cfg.positionOrder+1&& ...
    isint(cfg.attitudeMinSamples)&&cfg.attitudeMinSamples>=cfg.attitudeOrder+1,'Insufficient fit samples.');
assert(numel(cfg.sampleValid)==n&&all(ismember(cfg.sampleValid(:),[0 1])),'Invalid validity mask.');
assert(~(isfield(cfg,'aeroForceW')&&isfield(cfg,'aeroForceB')),'Specify one aerodynamic force frame only.');
q=toquat(att,cfg.attitudeFormat);
valid0=all(isfinite(p),2)&all(isfinite(q),2)&logical(cfg.sampleValid(:));
s0=segments(t,valid0,cfg.maxGapS);
% Make quaternion signs continuous within each uninterrupted segment.
for i=2:n
    if s0(i)>0&&s0(i)==s0(i-1)&&dot(q(i,:),q(i-1,:))<0, q(i,:)=-q(i,:); end
end
if cfg.attitudeWindowS>0
    [q,~,~]=localpoly(t,q,s0,cfg.attitudeWindowS,cfg.attitudeOrder,cfg.attitudeMinSamples);
end
qn=sqrt(sum(q.^2,2)); goodQ=all(isfinite(q),2)&qn>1e-10;
q(goodQ,:)=q(goodQ,:)./qn(goodQ); q(~goodQ,:)=NaN;
R=nan(3,3,n); pCoM=nan(n,3); axisW=nan(n,3);
for i=find(valid0&goodQ).'
    R(:,:,i)=cfg.R_WV*qrot(q(i,:))*cfg.R_OB; % B -> W
    pCoM(i,:)=(cfg.R_WV*(cfg.positionScale*p(i,:).')+R(:,:,i)*r).';
    axisW(i,:)=(R(:,:,i)*b).';
end
s=segments(t,all(isfinite(pCoM),2),cfg.maxGapS);
[pFit,v,a]=localpoly(t,pCoM,s,cfg.positionWindowS,cfg.positionOrder,cfg.minFitSamples);
valid=all(isfinite(a),2)&all(isfinite(v),2)&all(isfinite(axisW),2);
F=cfg.massKg*(a-cfg.gW.'); T=sum(F.*axisW,2); Fperp=F-T.*axisW;
FB=nan(n,3); vB=nan(n,3); corr=nan(n,1); corrPerp=nan(n,3); aero=nan(n,3);
if isfield(cfg,'aeroForceW'), assert(isequal(size(cfg.aeroForceW),[n 3]),'aeroForceW must be Nx3 N.'); end
if isfield(cfg,'aeroForceB'), assert(isequal(size(cfg.aeroForceB),[n 3]),'aeroForceB must be Nx3 N.'); end
for i=find(valid).'
    Ri=R(:,:,i); FB(i,:)=(Ri.'*F(i,:).').'; vB(i,:)=(Ri.'*v(i,:).').';
    if isfield(cfg,'aeroForceW'), aero(i,:)=cfg.aeroForceW(i,:);
    elseif isfield(cfg,'aeroForceB'), aero(i,:)=(Ri*cfg.aeroForceB(i,:).').'; end
    if all(isfinite(aero(i,:)))
        fc=F(i,:)-aero(i,:); corr(i)=dot(fc,axisW(i,:));
        corrPerp(i,:)=fc-corr(i)*axisW(i,:);
    end
end
T(~valid)=NaN; F(~valid,:)=NaN; Fperp(~valid,:)=NaN;
perpNorm=sqrt(sum(Fperp.^2,2));
out=struct('t_s',t,'valid',valid,'segment',s,'inputValid',valid0,'R_WB',R, ...
    'axisW',axisW,'pCoM_raw_W_m',pCoM,'pW_m',pFit,'vW_mps',v,'vB_mps',vB,'aW_mps2',a, ...
    'forceW_N',F,'forceB_N',FB,'T_eff_N',T,'transverseW_N',Fperp, ...
    'transverseNorm_N',perpNorm,'aeroModelW_N',aero,'T_corr_N',corr, ...
    'correctedTransverseW_N',corrPerp,'negativeEff',valid&T<0, ...
    'negativeCorr',valid&isfinite(corr)&corr<0,'cfg',cfg);
% Exports retain invalid samples as NaN and carry a validity flag.
out.series=array2table([t double(valid) s pFit v a axisW F FB T Fperp perpNorm corr corrPerp], ...
 'VariableNames',{'t_s','valid','segment','px_m','py_m','pz_m','vx_mps','vy_mps','vz_mps', ...
 'ax_mps2','ay_mps2','az_mps2','bx','by','bz','Fx_N','Fy_N','Fz_N','FBx_N','FBy_N','FBz_N', ...
 'T_eff_N','FperpX_N','FperpY_N','FperpZ_N','FperpNorm_N','T_corr_N','FcperpX_N','FcperpY_N','FcperpZ_N'});
end

function cfg=def(cfg,k,v)
if ~isfield(cfg,k), cfg.(k)=v; end
end
function yes=isint(x)
yes=isscalar(x)&&isfinite(x)&&x==floor(x);
end
function checkrot(R)
assert(isequal(size(R),[3 3])&&all(isfinite(R(:)))&&norm(R.'*R-eye(3),'fro')<1e-8&&abs(det(R)-1)<1e-8, ...
    'Frame mapping must be a proper rotation (not a reflection).');
end
function q=toquat(a,fmt)
if strcmpi(fmt,'quat_wxyz')
    assert(size(a,2)==4,'Quaternion must have four columns [w x y z].'); q=a;
elseif strcmpi(fmt,'euler_zyx_deg')||strcmpi(fmt,'euler_zyx_rad')
    assert(size(a,2)==3,'Euler input must be [roll pitch yaw].');
    if strcmpi(fmt,'euler_zyx_deg'), a=a*pi/180; end
    c=cos(a/2); s=sin(a/2); cr=c(:,1); cp=c(:,2); cy=c(:,3); sr=s(:,1); sp=s(:,2); sy=s(:,3);
    q=[cr.*cp.*cy+sr.*sp.*sy, sr.*cp.*cy-cr.*sp.*sy, ...
       cr.*sp.*cy+sr.*cp.*sy, cr.*cp.*sy-sr.*sp.*cy];
elseif strcmpi(fmt,'rotvec_rad')||strcmpi(fmt,'rotvec_deg')
    assert(size(a,2)==3,'Rotation vector must be [rx ry rz].');
    if strcmpi(fmt,'rotvec_deg'), a=a*pi/180; end
    theta=sqrt(sum(a.^2,2)); f=0.5*ones(size(theta)); k=theta>1e-8;
    f(k)=sin(theta(k)/2)./theta(k); q=[cos(theta/2),a.*f];
else, error('Unknown attitude convention. Convert explicitly before using this estimator.'); end
qn=sqrt(sum(q.^2,2)); ok=all(isfinite(q),2)&qn>1e-10;
q(ok,:)=q(ok,:)./qn(ok); q(~ok,:)=NaN;
end
function R=qrot(q)
w=q(1); x=q(2); y=q(3); z=q(4);
R=[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w); ...
   2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w); ...
   2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)];
end
function s=segments(t,ok,maxgap)
s=zeros(numel(t),1); k=0;
for i=1:numel(t)
    if ~ok(i), continue; end
    if i==1||~ok(i-1)||t(i)-t(i-1)>maxgap, k=k+1; end
    s(i)=k;
end
end
function [y0,y1,y2]=localpoly(t,y,s,win,d,minpts)
% Centered full-window polynomial; actual timestamps; uniform sample weights.
% No derivative across gaps, no endpoint extrapolation. Units via h scaling.
n=numel(t); y0=nan(size(y)); y1=y0; y2=y0; h=win/2;
if isempty(s)||max(s)==0, return; end
% tolerance only for floating point roundoff at a window boundary.
tol=32*eps(max(1,max(abs(t))));
for k=1:max(s)
    ix=find(s==k); a=ix(1); z=ix(end); L=a; U=a;
    for i=a:z
        if t(i)-t(a)<h-tol||t(z)-t(i)<h-tol, continue; end
        while L<z&&t(L)<t(i)-h-tol, L=L+1; end
        while U<z&&t(U+1)<=t(i)+h+tol, U=U+1; end
        if U-L+1<minpts, continue; end
        x=(t(L:U)-t(i))/h; A=ones(numel(x),d+1);
        for j=1:d, A(:,j+1)=x.^j; end
        if cond(A)>1e8, continue; end
        % Center dependent variable for numerical stability at large positions.
        C=A\(y(L:U,:)-y(i,:)); y0(i,:)=C(1,:)+y(i,:);
        if d>=1, y1(i,:)=C(2,:)/h; end
        if d>=2, y2(i,:)=2*C(3,:)/h^2; end
    end
end
end
