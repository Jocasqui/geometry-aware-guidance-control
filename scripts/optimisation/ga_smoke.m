function report=ga_smoke(repoRoot)
% First real Simulink gate: reference, G01, repeated G01.
% MATLAB + Simulink + Control System + System Identification Toolboxes.
if nargin==0,repoRoot=fileparts(fileparts(fileparts(mfilename('fullpath'))));end
c=ga_config("smoke"); [s,c]=ga_session(repoRoot,c);
ref=ga_prepare(s.P0,c);
report=struct('mode',"SMOKE_NOT_PAPER_REPRODUCTION",'Act_Kp',s.Act_Kp, ...
    'Act_Tp1',s.Act_Tp1,'policy',ref.policy,'motorPermutation',c.motorPermutation);
report.reference=ga_evaluate(s,s.P0,struct('source',"DICTIONARY_BASELINE"),c,ref.policy);
[P,G,why]=ga_geometry(ga_g01(),s.P0,c); assert(~isempty(P),char(why));
report.G01=ga_evaluate(s,P,G,c,ref.policy);
report.G01_repeat=ga_evaluate(s,P,G,c,ref.policy);
report.repeatError=max(abs(report.G01.J-report.G01_repeat.J));
report.pass=report.reference.valid&&report.G01.valid&&report.G01_repeat.valid&&report.repeatError<1e-7;
disp(report); clear s
end
