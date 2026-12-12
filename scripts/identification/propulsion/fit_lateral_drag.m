function fit = fit_lateral_drag(out,windW,trainMask,testMask,model)
% Exploratory BODY x/y drag regression: F_j = -d_j*v_air,j - q_j*|v_air,j|*v_air,j.
% Assumes thrust along +/- body z, known wind, no other lateral forces.
% No axial coefficients inferred. Unconstrained LS, negative values flagged.
n=numel(out.t_s); assert(norm(abs(out.cfg.thrustAxisB(:))-[0;0;1])<1e-8,'Requires thrust axis +/- body z.');
if isequal(size(windW),[1 3]), windW=repmat(windW,n,1); end
assert(isequal(size(windW),[n 3]),'windW must be 1x3 or Nx3 m/s.');
assert(numel(trainMask)==n&&numel(testMask)==n,'Masks must be length N.');
trainMask=logical(trainMask(:)); testMask=logical(testMask(:));
assert(~any(trainMask&testMask),'Training and test must not overlap.');
assert(strcmp(model,'linear')||strcmp(model,'linear_quadratic'),'Choose linear or linear_quadratic.');
va=nan(n,3); for i=find(out.valid).', va(i,:)=(out.R_WB(:,:,i).'*(out.vW_mps(i,:)-windW(i,:)).').'; end
fit=struct(); fit.model=model; fit.vAirB_mps=va; fit.predictionB_N=nan(n,3);
for j=1:2
    x=va(:,j); A=-x;
    if strcmp(model,'linear_quadratic'), A=[A -abs(x).*x]; end
    y=out.forceB_N(:,j); ok=out.valid&all(isfinite(A),2)&isfinite(y);
    tr=ok&trainMask; te=ok&testMask; B=A(tr,:); d=size(A,2);
    z=sqrt(sum(B.^2,1)); r=0; c=Inf; beta=nan(d,1);
    if sum(tr)>=max(d+1,5)&&all(z>0)
        S=B./z; r=rank(S); c=cond(S);
        if r==d&&c<1e8, beta=B\y(tr); end
    end
    pred=A*beta; fit.predictionB_N(:,j)=pred;
    e=pred-y; trainRMSE=NaN; testRMSE=NaN;
    if any(tr), trainRMSE=sqrt(mean(e(tr).^2)); end
    if any(te), testRMSE=sqrt(mean(e(te).^2)); end
    fit.axis(j)=struct('beta',beta,'rank',r,'columns',d,'conditionScaled',c, ...
       'nTrain',sum(tr),'nTest',sum(te),'rmseTrain_N',trainRMSE,'rmseTest_N',testRMSE, ...
       'negativeCoefficient',any(beta<0),'weakCondition',c>100);
end
end
