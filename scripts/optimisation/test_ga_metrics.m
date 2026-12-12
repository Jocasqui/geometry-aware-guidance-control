function test_ga_metrics()
% Test ordered lap/gate accounting, objective adapter and Pareto selection.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'dynamics'));
c=ga_config();c.motorPermutation=1:4;
P0=struct('g',9.81,'J',eye(3)*.002,'kM',.012,'spins',[1;-1;1;-1], ...
    'Dv',diag([.035 .035 .045]),'Domega',diag([.00035 .00035 .00025]), ...
    'T_max',1.8639*ones(4,1));
[P,~,why]=ga_geometry(c.baselineDesign,P0,c);assert(why=="");
[W,curves]=ga_track(c,1);p=[];
for j=1:size(W,2)-1
    a=linspace(0,1,50);p=[p,(1-a).*W(:,j)+a.*W(:,j+1)]; %#ok<AGROW>
end
p=p.'; n=size(p,1); T=repmat(P.T_hover.',n,1);
L=struct('t',(0:n-1)'*.01,'position',[p,repmat(c.altitude,n,1)], ...
    'velocity',zeros(n,3),'state',zeros(n,9),'thrust_N',T, ...
    'ESC',T./P.T_max.','ESC_raw',T./P.T_max.','waypoints',W);
M=ga_metrics(L,P,c,curves);assert(M.valid && M.gatesPassed==size(W,2)-1);
Q=L; Q.position(:,:)=repmat([0 0 c.altitude],n,1);
M=ga_metrics(Q,P,c,curves);assert(~M.completed && ~M.valid);
Q=L;Q.ESC_raw(:)=2;M=ga_metrics(Q,P,c,curves);assert(~M.valid);
assert(isequal(ga_nondominated([1 2;2 1;3 3]),[true;true;false]));
f=ga_ev_objective([1 2;3 4],struct('nvars',2,'nobj',2,'evaluateFcn',@(x)[sum(x),prod(x)]));
assert(isequal(f,[3 2;7 12]));
disp('METRICS_PARETO_ADAPTER_TESTS_PASS');
end
