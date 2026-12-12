function [U,info] = align_esc_commands(tV,tESC,rawU,clockScale,clockOffsetS,maxAgeS)
% Explicit clock mapping: t_Vicon = clockScale*t_ESC + clockOffsetS.
% Times in seconds on consistent origins; positive offset delays ESC stamps.
% ZOH only. No extrapolation beyond last ESC timestamp. No invented commands.
tV=tV(:); tESC=tESC(:); rawU=double(rawU);
assert(all(isfinite(tV))&&all(diff(tV)>0)&&all(isfinite(tESC))&&all(diff(tESC)>0),'Invalid timestamp vectors.');
assert(numel(tESC)>=2&&isequal(size(rawU),[numel(tESC),4]),'Require four motor commands.');
assert(all(isnan(rawU(:))|(isfinite(rawU(:))&rawU(:)>=0&rawU(:)<=1)),'Explicitly normalize motor commands.');
assert(isscalar(clockScale)&&isfinite(clockScale)&&clockScale>0&&isscalar(clockOffsetS)&&isfinite(clockOffsetS)&&isscalar(maxAgeS)&&isfinite(maxAgeS)&&maxAgeS>0,'Invalid clock/age parameters.');
tE=clockScale*tESC+clockOffsetS; U=nan(numel(tV),4); age=nan(numel(tV),1); index=nan(numel(tV),1);
j=1;
for i=1:numel(tV)
    if tV(i)<tE(1)||tV(i)>tE(end), continue; end
    while j<numel(tE)&&tE(j+1)<=tV(i), j=j+1; end
    age(i)=tV(i)-tE(j); index(i)=j;
    if age(i)<=maxAgeS&&all(isfinite(rawU(j,:))), U(i,:)=rawU(j,:); end
end
info=struct('ageS',age,'sourceIndex',index,'valid',all(isfinite(U),2),'clockScale',clockScale,'clockOffsetS',clockOffsetS, ...
    'medianESCIntervalS',median(diff(tE)),'medianViconIntervalS',median(diff(tV)), ...
    'downsampleWarning',median(diff(tE))<.8*median(diff(tV)));
if info.downsampleWarning, warning('ESC faster than Vicon: ZOH sampling can miss intervening updates. For high-frequency identification, propagate on original motor timestamp grid; this helper does not do that.'); end
end
