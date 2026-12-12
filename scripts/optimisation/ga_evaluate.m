function R=ga_evaluate(s,P,G,c,policy)
% Bidirectional repeated conditions with frozen controller design policy.
R=struct('geometry',G,'valid',false,'reason',"",'J',nan(1,6),'runs',[]);
S=ga_prepare(P,c,policy);
R.linearMinimumDamping=S.minimumDamping;
R.linearMaxRealPole=max(real(S.actuatorCascadePoles));
if ~S.stable, R.reason="LOCAL_LINEAR_STABILITY"; return; end
A=ga_simulate(s,P,S,c,1); B=ga_simulate(s,P,S,c,-1);
R.runs=[A B];
% For maximizing speed, retain the lower value. For all other reported
% diagnostics retain the larger value; J4 is a demand/peak diagnostic.
R.J=[min(A.J(1:2),B.J(1:2)) max(A.J(3:6),B.J(3:6))];
R.valid=A.valid&&B.valid;
if ~R.valid, R.reason="LAP_OR_ENVELOPE"; end
end
