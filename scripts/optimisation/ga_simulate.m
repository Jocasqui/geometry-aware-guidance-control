function [M,trace]=ga_simulate(s,P,S,c,mirror)
% Execute the original Simulink GNC, actuators and nonlinear model in scratch.
mdl=s.mdl; [W,curve]=ga_track(c,mirror);
assert(strcmp(get_param(mdl,'FileName'),fullfile(s.scratch,[mdl '.slx'])));
opened=Simulink.data.dictionary.getOpenDictionaryPaths('DroneGeoParams.sldd');
assert(numel(opened)==1 && strcmp(opened{1},fullfile(s.scratch,'DroneGeoParams.sldd')));
assert(all(abs(P.T_max-s.Act_Kp)<1e-12),'Actuator bound mismatch');
assignin(s.mw,'GA_P',P);
% Explicitly replace every geometry-dependent value used by the original InitFcn.
setg(mdl,'m',P.m); setg(mdl,'Ixx',P.J(1,1)); setg(mdl,'Iyy',P.J(2,2));
setg(mdl,'Izz',P.J(3,3)); setg(mdl,'X_trim',S.X); setg(mdl,'T_trim_user',S.T);
setg(mdl,'DeltaX0',zeros(9,1)); setg(mdl,'Trim_Point',1);
setg(mdl,'SelPath',uint8(1)); setg(mdl,'UseTauTest',uint8(1));
setg(mdl,'K_rate',S.Kr); setg(mdl,'K_ang',S.Ka); setg(mdl,'K_att',[S.Ka S.Kr]);
setg(mdl,'pqr_ref_hi',c.pqrMax(:)); setg(mdl,'pqr_ref_lo',-c.pqrMax(:));
setg(mdl,'tilt_max',c.tiltLimit);
% Outer bounding box of the real nonnegative rotor thrust set; individual
% ESC saturation remains active, and saturation exposure is measured.
hi=sum(max(P.M,0).*P.T_max.',2); lo=sum(min(P.M,0).*P.T_max.',2);
setg(mdl,'w_cmd_hi',hi); setg(mdl,'w_cmd_lo',lo);
setg(mdl,'T_max_nominal',P.T_max);
set_param(Simulink.ID.getHandle([mdl ':3233']),'Value',mat2str(W,17));
set_param(Simulink.ID.getHandle([mdl ':3247']),'Value',num2str(c.nominalSpeed,17));
set_param(Simulink.ID.getHandle([mdl ':3177']),'Value',num2str(c.altitude,17));
in=Simulink.SimulationInput(mdl);
in=in.setModelParameter('StopTime',num2str(c.duration,17),'MaxStep',num2str(c.sampleStep,17));
o=sim(in);
% A callback or data shadowing error is an integration fault, not a bad genome.
Pg=Simulink.data.evalinGlobal(mdl,'P'); Pw=evalin(s.mw,'P');
for Q={Pg,Pw}
    q=Q{1};
    assert(norm(q.M-P.M,'fro')<1e-12 && norm(q.J-P.J,'fro')<1e-12 && ...
        abs(q.m-P.m)<1e-12 && norm(q.T_max_nominal-P.T_max)<1e-12,'Candidate P overwritten');
end
assert(norm(Simulink.data.evalinGlobal(mdl,'M')-P.M,'fro')<1e-12);
assert(norm(Simulink.data.evalinGlobal(mdl,'Minv')*P.M-eye(4),'fro')<1e-9);
assert(norm(Simulink.data.evalinGlobal(mdl,'T_trim')-S.T)<1e-10);
assert(norm(Simulink.data.evalinGlobal(mdl,'K_rate')-S.Kr,'fro')<1e-12);
assert(norm(Simulink.data.evalinGlobal(mdl,'K_ang')-S.Ka,'fro')<1e-12);
logs=o.logsout;
names={'GA_pos','GA_vel','GA_state','GA_thrust_actual','GA_ESC_saturated','GA_ESC_raw'};
width=[3 3 9 4 4 4]; data=cell(1,6); times=cell(1,6);
for i=1:6
    el=logs.get(names{i}); assert(~isempty(el),'Missing log: %s',names{i});
    [times{i},data{i}]=unpack(el.Values,width(i));
end
t0=max(cellfun(@(v)v(1),times)); t1=min(cellfun(@(v)v(end),times));
assert(t0<=c.sampleStep && t1>t0+1,'Incomplete logging interval');
t=(t0:c.sampleStep:t1).';
for i=1:6
    meth='linear'; if i>=5, meth='previous'; end
    data{i}=interp1(times{i},data{i},t,meth);
end
trace=struct('t',t,'position',data{1},'velocity',data{2},'state',data{3}, ...
    'thrust_N',data{4},'ESC',data{5},'ESC_raw',data{6},'waypoints',W);
M=ga_metrics(trace,P,c,curve);
end
function setg(m,n,v)
Simulink.data.assigninGlobal(m,n,v);
end
function [t,d]=unpack(ts,width)
assert(isa(ts,'timeseries'),'Expected a timeseries log');
t=double(ts.Time(:)); n=numel(t); raw=double(ts.Data);
if ts.IsTimeFirst
    d=reshape(raw,n,[]);
else
    d=reshape(raw,[],n).';
end
assert(size(d,2)==width && n>=2,'Unexpected signal dimensions');
[t,ix]=unique(t,'last'); d=d(ix,:);
assert(all(isfinite(d(:)))&&all(diff(t)>0),'Invalid signal log');
end
