function fit = identify_propulsion(out,U,FaW,opt)
% Conditional first-order propulsion identification. Base MATLAB.
% out: output of estimate_collective_thrust; U: Nx4 final motor commands [0,1],
% on the SAME time grid, ZOH between samples; FaW: Nx3 external aero model [N].
% Explicitly provide FaW=zeros(N,3) only for the no-aero hypothesis.
% No physical ceiling or parameter update is authorised by a CANDIDATE result.
if nargin<4, opt=struct; end
opt=def(opt,'model','collective'); opt=def(opt,'observation','aware');
opt=def(opt,'tauBoundsS',[.015 .20]); opt=def(opt,'trainFraction',.65);
opt=def(opt,'inputRatioMin',.02); opt=def(opt,'inputStdMin',.005);
opt=def(opt,'sensitivityRatioMin',1e-3); opt=def(opt,'aeroLabel','user-supplied hypothesis');
t=out.t_s(:); n=numel(t); U=double(U); FaW=double(FaW); b=out.axisW;
assert(isequal(size(U),[n 4])&&isequal(size(FaW),[n 3]),'U and FaW must be Nx4 and Nx3.');
assert(all(isfinite(t))&&all(diff(t)>0),'Time must increase strictly.');
assert(all(isnan(U(:))|(isfinite(U(:))&U(:)>=0&U(:)<=1)), 'Normalize commands explicitly; no clipping.');
assert(all(isnan(FaW(:))|isfinite(FaW(:))),'Invalid aero force.');
assert(ismember(opt.model,{'collective','individual'})&&ismember(opt.observation,{'aware','naive'}),'Unknown option.');
assert(numel(opt.tauBoundsS)==2&&all(isfinite(opt.tauBoundsS))&&opt.tauBoundsS(1)>0&&opt.tauBoundsS(2)>opt.tauBoundsS(1),'Invalid tau bounds.');
assert(opt.trainFraction>0&&opt.trainFraction<1,'Invalid split.');
lo=opt.tauBoundsS(1); hi=opt.tauBoundsS(2); cfg=out.cfg; h=cfg.positionWindowS/2;
% Work only inside contiguous valid pose/command/aero segments. Reset unit
% actuator response after a gap; discard six upper-bound time constants.
good=out.segment(:)>0&all(isfinite(b),2)&all(isfinite(U),2)&all(isfinite(FaW),2);
starts=find(good&[true;~good(1:end-1)|diff(t)>cfg.maxGapS|diff(out.segment(:))~=0]);
ends=find(good&[~good(2:end)|diff(t)>cfg.maxGapS|diff(out.segment(:))~=0;true]);
assert(numel(starts)==numel(ends),'Segment construction failed.');
I=cell(n,1); J=I; V=I; eligible=false(n,1); tol=32*eps(max(1,max(abs(t))));
for s=1:numel(starts)
    a=starts(s); z=ends(s); L=a; H=a;
    for i=a:z
        if ~out.valid(i)||t(i)-t(a)<6*hi+h-tol||t(z)-t(i)<h-tol, continue; end
        while L<z&&t(L)<t(i)-h-tol, L=L+1; end
        while H<z&&t(H+1)<=t(i)+h+tol, H=H+1; end
        if H-L+1<cfg.minFitSamples, continue; end
        x=(t(L:H)-t(i))/h; A=ones(numel(x),cfg.positionOrder+1);
        for k=1:cfg.positionOrder, A(:,k+1)=x.^k; end
        if cond(A)>1e8, continue; end
        C=pinv(A); w=2*C(3,:)/h^2;
        I{i}=repmat(i,numel(w),1); J{i}=(L:H).'; V{i}=w(:); eligible(i)=true;
    end
end
D2=sparse(vertcat(I{:}),vertcat(J{:}),vertcat(V{:}),n,n);
cut=t(1)+opt.trainFraction*(t(end)-t(1));
% Guard position AND attitude filter support on either side of split.
guard=h+cfg.attitudeWindowS/2;
tr=eligible&t<cut-guard; te=eligible&t>cut+guard;
assert(nnz(tr)>50&&nnz(te)>50,'Insufficient separated data; no fit attempted.');
if strcmp(opt.model,'collective'), Ufit=mean(U,2); else, Ufit=U; end
q=size(Ufit,2); Fobs=observe(FaW); y=out.T_eff_N-Fobs;
uc=Ufit(tr,:)-mean(Ufit(tr,:),1); d=svd(uc,'econ');
fit=struct('status','REJECT_EXCITATION','model',opt.model,'observation',opt.observation, ...
    'aeroLabel',opt.aeroLabel,'trainMask',tr,'testMask',te,'inputRatio',ratio(d),'opt',opt);
if fit.inputRatio<opt.inputRatioMin||min(std(Ufit(tr,:),1,1))<opt.inputStdMin, return; end
% Variable projection: positive linear gains, bounded nonlinear time constants.
seeds=[repmat(.18,1,q);repmat(.45,1,q);linspace(.23,.48,q)];
options=optimset('Display','off','TolX',1e-7,'TolFun',1e-9,'MaxIter',1600,'MaxFunEvals',2500);
best=Inf; bestx=[]; flag=0; costs=nan(3,1);
for k=1:3
    x0=log(seeds(k,:)./(1-seeds(k,:)));
    [xx,fval,ef]=fminsearch(@objective,x0,options); costs(k)=fval;
    if fval<best, best=fval; bestx=xx; flag=ef; end
end
tau=decode(bestx); B=basis(Ufit,tau); K=positiveLS(B(tr,:),y(tr)); pred=B*K;
% Sensitivity to log K and log tau; includes dynamics and observation.
S=B(tr,:).*K.'; dl=1e-4;
for j=1:q
    ta=tau; tb=tau; ta(j)=ta(j)*exp(dl); tb(j)=tb(j)*exp(-dl);
    pp=basis(Ufit,ta)*K; pm=basis(Ufit,tb)*K;
    S(:,q+j)=(pp(tr)-pm(tr))/(2*dl);
end
sv=svd(S,'econ'); sr=ratio(sv); boundary=any(tau<=lo+(hi-lo)*.001|tau>=hi-(hi-lo)*.001)||any(K<=1e-6);
fit.status='CANDIDATE'; if sr<opt.sensitivityRatioMin||boundary||flag<=0, fit.status='REJECT_CONDITION_OR_BOUNDARY'; end
fit.K_N=K; fit.tau_s=tau(:); fit.K_sum_N=sum(K); fit.sensitivityRatio=sr; fit.sensitivitySingularValues=sv;
fit.exitflag=flag; fit.multiStartCosts=costs; fit.trainRMSE_N=sqrt(mean((pred(tr)-y(tr)).^2));
fit.testRMSE_N=sqrt(mean((pred(te)-y(te)).^2)); fit.predictedEff_N=pred+Fobs; fit.predictedEff_N(~eligible)=NaN;
fit.measuredEff_N=out.T_eff_N; fit.residual_N=fit.predictedEff_N-out.T_eff_N;
fit.predictedRotor_N=nan(n,1);
for s=1:numel(starts), ix=starts(s):ends(s); fit.predictedRotor_N(ix)=unitresponse(t(ix),Ufit(ix,:),tau)*K; end
fit.predictedRotor_N(~eligible)=NaN;
% Optional frozen original model: same measurement chain and reserved samples.
if isfield(opt,'baselineK_N')||isfield(opt,'baselineTau_s')
    assert(isfield(opt,'baselineK_N')&&isfield(opt,'baselineTau_s'),'Supply both baseline arrays.');
    kb=opt.baselineK_N(:); tb=opt.baselineTau_s(:).';
    assert(numel(kb)==4&&numel(tb)==4&&all(isfinite(kb))&&all(kb>0)&&all(isfinite(tb))&&all(tb>0&tb<=hi),'Baseline must contain four gains and taus within burn-in upper bound.');
    pb=basis(U,tb)*kb+Fobs; fit.baselineTestRMSE_N=sqrt(mean((pb(te)-out.T_eff_N(te)).^2));
end
    function tau=decode(x)
        tau=lo+(hi-lo)./(1+exp(-max(-60,min(60,x))));
    end
    function val=objective(x)
        Bx=basis(Ufit,decode(x)); kx=positiveLS(Bx(tr,:),y(tr)); e=Bx(tr,:)*kx-y(tr); val=mean(e.^2);
    end
    function Y=observe(F)
        % Gravity is constant; D2 integrates it exactly and compensation cancels.
        if strcmp(opt.observation,'naive'), Y=sum(F.*b,2); return; end
        p=zeros(n,3);
        for ss=1:numel(starts)
            ix=starts(ss):ends(ss); dd=diff(t(ix)); f=F(ix,:);
            v=[zeros(1,3);cumsum(dd.*(f(1:end-1,:)+f(2:end,:))/2,1)];
            p(ix,:)=[zeros(1,3);cumsum(dd.*v(1:end-1,:)+dd.^2.*(f(1:end-1,:)/3+f(2:end,:)/6),1)];
        end
        Y=sum((D2*p).*b,2);
    end
    function Bx=basis(Ux,tx)
        z=zeros(size(Ux));
        for ss=1:numel(starts), ix=starts(ss):ends(ss); z(ix,:)=unitresponse(t(ix),Ux(ix,:),tx); end
        Bx=zeros(n,size(Ux,2));
        for jj=1:size(Ux,2), Bx(:,jj)=observe(b.*z(:,jj)); end
    end
end
function z=unitresponse(t,u,tau)
z=zeros(size(u)); z(1,:)=u(1,:); tau=tau(:).'; dt=diff(t);
if isempty(dt), return; end
if max(abs(dt-median(dt)))<1e-10
    a=exp(-median(dt)./tau);
    for j=1:size(u,2), z(2:end,j)=filter(1-a(j),[1 -a(j)],u(1:end-1,j),a(j)*u(1,j)); end
else
    for k=1:numel(dt), a=exp(-dt(k)./tau); z(k+1,:)=a.*z(k,:)+(1-a).*u(k,:); end
end
end
function k=positiveLS(A,y)
% NNLS via active subset enumeration (at most four unknowns).
q=size(A,2); k=zeros(q,1); cost=sum(y.^2);
for s=1:2^q-1
    ix=find(bitget(s,1:q)); B=A(:,ix);
    if rank(B)<numel(ix), continue; end
    c=B\y; if any(c<0), continue; end
    e=B*c-y; f=e.'*e;
    if f<cost, k(:)=0; k(ix)=c; cost=f; end
end
end
function r=ratio(s)
if isempty(s)||s(1)<=eps, r=0; else, r=s(end)/s(1); end
end
function opt=def(opt,k,v)
if ~isfield(opt,k), opt.(k)=v; end
end
