function info=ga_probe_evMOGA()
% Check the installed official v1.71 API on a cheap analytic problem.
% No substitute solver: fail if the installation/API is incompatible.
solver=which('evMOGA'); assert(~isempty(solver), ...
    'Install official ev-MOGA from MATLAB File Exchange 31080');
old=rng; guard=onCleanup(@()rng(old)); rng(17,'twister');
e=struct('objfun','ga_ev_objective','objfun_dim',2, ...
    'searchspaceLB',[0 0],'searchspaceUB',[1 1], ...
    'Nind_P',20,'Nind_GA',8,'Generations',3,'n_div',10);
e.param=struct('nvars',2,'nobj',2,'evaluateFcn', ...
    @(z)[sum(z.^2),sum((z-1).^2)]);
[F,X,~]=evMOGA(e);
assert(~isempty(F)&&size(F,2)==2&&size(X,2)==2&&size(X,1)==size(F,1));
assert(all(X(:)>=0)&&all(X(:)<=1));
check=ga_ev_objective(X,e.param);
assert(max(abs(check-F),[],'all')<1e-8,'ev-MOGA objective or output ordering mismatch');
info=struct('solver',solver,'frontCount',size(F,1),'status',"API_PROBE_PASS");
disp(info); clear guard
end
