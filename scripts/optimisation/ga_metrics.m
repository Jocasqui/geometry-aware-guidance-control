function M=ga_metrics(L,P,c,curve)
% Ordered gate completion, time-weighted actual flight indices.
% J5 is normalized ESC RMS (proxy), never electrical energy/voltage.
t=L.t(:); W=L.waypoints; p=L.position; n=numel(t);
N=size(W,2)-1; assert(numel(curve)==N);
assert(all(isfinite([p(:);L.velocity(:);L.state(:);L.thrust_N(:);L.ESC(:);L.ESC_raw(:)])), ...
    'Nonfinite simulation logs');
k=1; last=n; complete=false; err=zeros(n,1); sect=false(n,1);
for i=1:n
    a=W(:,k); b=W(:,k+1); d=b-a; len=norm(d); u=d/len;
    z=p(i,1:2).'-a; progress=u.'*z;
    err(i)=norm(z-u*min(max(progress,0),len)); sect(i)=curve(k);
    % Require sequential gate passage with a radius smaller than half the segment.
    % No shortcuts via the reference segment index or jumping across the track.
    gate=min(c.gateRadius,.45*len);
    crossed=progress>=len && norm(z-progress*u)<=gate;
    near=norm(p(i,1:2).'-b)<=gate && progress>=len-gate;
    if crossed || near
        if k==N, complete=true; last=i; break; end
        k=k+1;
    end
end
idx=1:last; tt=t(idx); tt=tt-tt(1);
assert(last>=2,'Unexpected early completion');
speed=vecnorm(L.velocity(idx,1:2),2,2);
e=err(idx); section=sect(idx);
% Uniform sample grid supplied by ga_simulate; all indices restricted to first lap.
straight=speed(~section); turning=speed(section);
if isempty(straight)||isempty(turning), complete=false; end
v1=0; v2=0; if ~isempty(straight),v1=mean(straight);end
if ~isempty(turning),v2=mean(turning);end
acc=zeros(last,1);
for i=idx
    x=L.state(i,:).'; T=L.thrust_N(i,:).';
    f=NonlinearModel2_core(x,T,P);
    % Norm invariant under body-to-inertial rotation; undo rotating-frame term.
    acc(i)=norm(f(1:3)+cross(x(4:6),x(1:3)));
end
T=L.thrust_N(idx,:); U=L.ESC(idx,:); Uraw=L.ESC_raw(idx,:);
clip=any(abs(U-Uraw)>1e-6,2);
pitch=max(abs(L.state(idx,8)))*180/pi;
tilt=max(acos(max(-1,min(1,cos(L.state(idx,7)).*cos(L.state(idx,8))))));
M=struct('completed',complete,'gatesPassed',k-1+double(complete), ...
    'J',[v1 v2 tt(end) max(acc) sqrt(mean(U(:).^2)) pitch], ...
    'trackingRMS_m',sqrt(mean(e.^2)),'trackingPeak_m',max(e), ...
    'altitudePeakError_m',max(abs(p(idx,3)-c.altitude)), ...
    'thrustRMS_N',sqrt(mean(T(:).^2)),'clipFraction',mean(clip), ...
    'minimumThrust_N',min(T,[],'all'),'maximumThrust_N',max(T,[],'all'), ...
    'peakTilt_deg',rad2deg(tilt), ...
    'valid',false);
physical=all(T(:)>=-1e-6)&&all(all(T<=P.T_max.'+1e-6))&& ...
    all(U(:)>=-1e-6)&&all(U(:)<=1+1e-6);
M.valid=complete && physical && M.trackingRMS_m<=c.maxTrackRMS && ...
    M.trackingPeak_m<=c.maxTrackPeak && M.altitudePeakError_m<=c.maxAltitudeError && ...
    M.clipFraction<=c.maxClipFraction && tilt<=c.tiltLimit+deg2rad(1);
end
