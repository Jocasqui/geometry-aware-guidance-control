function [s,c]=ga_session(repoRoot,c)
% Open a disposable COPY of the original model and its dictionary.
% Never save the copied model or mutate the source dictionary.
mdl='NonlinearModelSimulink'; ddName='DroneGeoParams.sldd';
assert(~bdIsLoaded(mdl),'Close the original NonlinearModelSimulink first');
assert(isempty(Simulink.data.dictionary.getOpenDictionaryPaths(ddName)), ...
    'Close the original DroneGeoParams dictionary first');
repoRoot=char(repoRoot);
modelFile=fullfile(repoRoot,'sim','models',[mdl '.slx']);
dictFile=fullfile(repoRoot,'sim','data_dictionary',ddName);
assert(isfile(modelFile)&&isfile(dictFile),'Repository model or dictionary absent');
oldPath=path; oldDir=pwd; scratch=tempname; mkdir(scratch);
guard=onCleanup(@()cleanup(mdl,ddName,scratch,oldDir,oldPath));
copyfile(modelFile,fullfile(scratch,[mdl '.slx']));
copyfile(dictFile,fullfile(scratch,ddName));
addpath(genpath(fullfile(repoRoot,'scripts')),fullfile(repoRoot,'sim','sfunctions'));
cd(scratch);
assert(strcmp(which(ddName),fullfile(scratch,ddName)), ...
    'Scratch dictionary is not first on MATLAB path');
dd=Simulink.data.dictionary.open(fullfile(scratch,ddName));
assert(isempty(dd.DataSources),'Referenced dictionaries require a separate isolation review');
load_system(fullfile(scratch,[mdl '.slx']));
assert(strcmp(get_param(mdl,'FileName'),fullfile(scratch,[mdl '.slx'])));
opened=Simulink.data.dictionary.getOpenDictionaryPaths(ddName);
assert(numel(opened)==1 && strcmp(opened{1},fullfile(scratch,ddName)), ...
    'Dictionary isolation check failed');
% Build only the reference using the legacy dictionary. Reject any repair.
P0=buildP(mdl);
assert(~isfield(P0,'beta_eff') && P0.rankM==4,'Reference mixer was repaired or singular');
kp=double(Simulink.data.evalinGlobal(mdl,'Act_Kp'));
tp=double(Simulink.data.evalinGlobal(mdl,'Act_Tp1'));
assert(isscalar(kp)&&isfinite(kp)&&kp>0&&isscalar(tp)&&isfinite(tp)&&tp>0);
c.actuatorTau=tp;
P0.T_max=kp*ones(4,1); P0.T_max_nominal=P0.T_max;
P0.w_max=abs(P0.M)*P0.T_max;
P0.tau_max=P0.w_max(2:4); P0.Ttot_max=P0.w_max(1);
r=[P0.r1 P0.r2 P0.r3 P0.r4]; quadrants=[1 1;1 -1;-1 -1;-1 1];
ix=zeros(1,4);
for j=1:4
    q=find(sign(r(1,:))==quadrants(j,1) & sign(r(2,:))==quadrants(j,2));
    assert(isscalar(q),'Reference motor order ambiguous; audit axes and spins');
    ix(j)=q;
end
if ~isempty(c.motorPermutation)
    assert(isequal(c.motorPermutation(:),ix(:)),'Configured motor mapping conflicts with reference');
end
c.motorPermutation=ix;
ss=P0.spins(ix);
assert(ss(1)==ss(3)&&ss(2)==ss(4)&&ss(1)==-ss(2),'Unexpected motor spins');
% Patch only the in-memory callback of the copied SLX. It rebuilds P/M/Minv
% and publishes to both model workspace and dictionary exactly as before.
init=get_param(mdl,'InitFcn');
old='P = buildP(mdl);';
nom='P.T_max_nominal = 1.8639 * ones(4,1);';
assert(numel(strfind(init,old))==1 && numel(strfind(init,nom))==1, ...
    'InitFcn changed: inspect new model before running optimisation');
init=strrep(init,old,'P = evalin(get_param(mdl,''ModelWorkspace''),''GA_P'');');
init=strrep(init,nom,'P.T_max_nominal = P.T_max;');
init=strrep(init,'mdl = bdroot;','mdl = ''NonlinearModelSimulink'';');
set_param(mdl,'InitFcn',init,'FastRestart','off','SignalLogging','on', ...
    'SignalLoggingName','logsout','SignalLoggingSaveFormat','Dataset');
mw=get_param(mdl,'ModelWorkspace');
assignin(mw,'GA_P',P0);
% Stable SID contract at the inspected base commit. Fail rather than guess.
ph=ports(mdl,3155); mark(source(ph.Inport(1)),'GA_pos');
mark(source(ph.Inport(2)),'GA_vel');
ph=ports(mdl,166); mark(ph.Outport(1),'GA_state');
ph=ports(mdl,3041); mark(ph.Outport(1),'GA_thrust_actual');
ph=ports(mdl,3323); mark(ph.Outport(1),'GA_ESC_saturated');
ph=ports(mdl,2569); mark(ph.Outport(1),'GA_ESC_raw');
% Remove manual command steps; keep the original GNC and actuator dynamics.
boundary=Simulink.ID.getHandle([mdl ':3323']);
steps=find_system(boundary,'LookUnderMasks','all','FollowLinks','off','BlockType','Step');
for i=1:numel(steps)
    if iscell(steps), h=steps{i}; else, h=steps(i); end
    set_param(h,'Before','0','After','0');
end
s=struct('mdl',mdl,'mw',mw,'P0',P0,'Act_Kp',kp,'Act_Tp1',tp, ...
    'guard',guard,'scratch',scratch,'motorPermutation',ix);
end
function p=ports(mdl,id)
h=Simulink.ID.getHandle([mdl ':' num2str(id)]);
p=get_param(h,'PortHandles');
end
function h=source(in)
ln=get_param(in,'Line'); assert(ln~=-1,'Unconnected logging input');
h=get_param(ln,'SrcPortHandle'); assert(h~=-1,'No logging source');
end
function mark(h,n)
set_param(h,'DataLogging','on','DataLoggingNameMode','Custom', ...
    'DataLoggingName',n,'DataLoggingDecimateData','off');
end
function cleanup(mdl,ddName,scratch,oldDir,oldPath)
% Only touch files and model objects proven to belong to the scratch session.
try
    if bdIsLoaded(mdl) && strcmp(get_param(mdl,'FileName'),fullfile(scratch,[mdl '.slx']))
        close_system(mdl,0);
    end
    opened=Simulink.data.dictionary.getOpenDictionaryPaths(ddName);
    if numel(opened)==1 && strcmp(opened{1},fullfile(scratch,ddName))
        Simulink.data.dictionary.closeAll(ddName,'-discard');
    end
catch err
    warning('GA:Cleanup','Scratch cleanup: %s',err.message);
end
cd(oldDir); path(oldPath);
if bdIsLoaded(mdl) || ~isempty(Simulink.data.dictionary.getOpenDictionaryPaths(ddName))
    warning('GA:ScratchRetained','Model or dictionary still open; scratch retained: %s',scratch);
else
    try, rmdir(scratch,'s'); catch, warning('GA:ScratchRetained','Scratch retained: %s',scratch); end
end
end
