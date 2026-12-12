function result=ga_run_evMOGA(repoRoot,c,outDir)
% Official solver -> actual copied Simulink model -> feasible Pareto -> geometry.
% Start with ga_smoke; race mode is experimental until baseline passes.
if nargin<1||isempty(repoRoot)
    repoRoot=fileparts(fileparts(fileparts(mfilename('fullpath'))));
end
if nargin<2||isempty(c),c=ga_config("smoke");end
if nargin<3||isempty(outDir)
    outDir=fullfile(repoRoot,'ga_results',char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')));
end
assert(~isfolder(outDir)&&~isfile(outDir),'Use a new output directory');
mkdir(outDir); [ok,a]=fileattrib(outDir); assert(ok); outDir=a.Name;
assert(numel(c.objectiveIndex)==numel(c.objectiveSign) && ...
    all(ismember(c.objectiveIndex,1:6)) && all(abs(c.objectiveSign)==1) && ...
    numel(unique(c.objectiveIndex))==numel(c.objectiveIndex));
assert(numel(c.seeds)>=2 && numel(unique(c.seeds))==numel(c.seeds), ...
    'Use at least two distinct seeds');
api=ga_probe_evMOGA();
rng0=rng; rngGuard=onCleanup(@()rng(rng0));
[s,c]=ga_session(repoRoot,c);
policy=ga_prepare(s.P0,c); policy=policy.policy;
ref=ga_evaluate(s,s.P0,struct('source',"DICTIONARY_BASELINE"),c,policy);
cal=struct('Act_Kp',s.Act_Kp,'Act_Tp1',s.Act_Tp1,'P0',s.P0, ...
    'motorPermutation',c.motorPermutation,'policy',policy,'solver',api);
save(fullfile(outDir,'reference.mat'),'ref','cal','c');
assert(ref.valid,'Baseline did not pass the ordered lap/envelope: no optimisation');
nobj=numel(c.objectiveIndex); penalty=1e6;
cache=containers.Map('KeyType','char','ValueType','double');
records=struct('x',{},'R',{},'f',{});
solverRuns=cell(1,numel(c.seeds));
% Preserve v0.1 candidate and constructed reference in the evaluated archive.
objective(ga_g01()); objective(c.baselineDesign);
for q=1:numel(c.seeds)
    rng(c.seeds(q),'twister');
    e=struct('objfun','ga_ev_objective','objfun_dim',nobj, ...
        'searchspaceLB',c.lb,'searchspaceUB',c.ub,'Nind_P',c.population, ...
        'Nind_GA',8,'Generations',c.generations,'n_div',c.divisions);
    e.param=struct('nvars',7,'nobj',nobj,'evaluateFcn',@objective);
    [F,X,~]=evMOGA(e);
    assert(size(X,2)==7 && size(F,2)==nobj && size(X,1)==size(F,1), ...
        'Unexpected solver output shape');
    Fcheck=ga_ev_objective(X,e.param);
    assert(isempty(F)||max(abs(F-Fcheck),[],'all')<1e-7, ...
        'Returned solver front inconsistent with objective evaluations');
    solverRuns{q}=struct('seed',c.seeds(q),'front',F,'set',X);
    save(fullfile(outDir,'checkpoint.mat'),'records','solverRuns','cal','c','ref','-v7.3');
end
valid=arrayfun(@(v)v.R.valid,records);
assert(any(valid),'No feasible candidate; inspect checkpoint.mat');
feasible=records(valid); F=vertcat(feasible.f);
coarse=feasible(ga_nondominated(F));
% Re-evaluate the whole observed coarse front at a tighter maximum step.
% Geometry, track, physical limits and controller design policy stay fixed.
fine=c; fine.sampleStep=c.sampleStep/2;
refFine=ga_evaluate(s,s.P0,struct('source',"DICTIONARY_BASELINE"),fine,policy);
save(fullfile(outDir,'reference_fine.mat'),'refFine');
assert(refFine.valid,'Refined reference failed; stop');
refined=struct('x',{},'R',{},'f',{});
for i=1:numel(coarse)
    [P,G,why]=ga_geometry(coarse(i).x,s.P0,c);
    assert(~isempty(P),char(why));
    R=ga_evaluate(s,P,G,fine,policy);
    if R.valid
        refined(end+1)=struct('x',coarse(i).x,'R',R,'f',signed_cost(R)); %#ok<AGROW>
    end
end
assert(~isempty(refined),'No candidate survived numerical refinement');
F=vertcat(refined.f); refined=refined(ga_nondominated(F));
F=vertcat(refined.f); X=vertcat(refined.x);
z=min(F,[],1); span=max(F,[],1)-z; span(span<1e-12)=1;
[~,chosen]=min(vecnorm((F-z)./span,2,2));
[~,extreme]=min(F,[],1);
result=struct('status',"EXPLORATORY_SIMULINK_NOT_EXPERIMENTALLY_VALIDATED", ...
    'reference',refFine,'calibration',cal,'config',fine,'solverRuns',{solverRuns}, ...
    'evaluations',numel(records),'feasibleCount',nnz(valid), ...
    'front',F,'set',X,'refined',{refined},'selectedIndex',chosen, ...
    'extremeIndices',extreme,'candidate',refined(chosen).R);
save(fullfile(outDir,'result.mat'),'result','records','-v7.3');
ga_export(refined(chosen).R.geometry,refined(chosen).R,F,X,chosen,fine,outDir);
fprintf('GEOMETRY_EXPORTED %s\n',outDir);
% Cleanup objects release the scratch session and RNG at function exit.

    function f=objective(x)
        x=reshape(double(x),1,[]);
        key=sprintf('%.17g,',x);
        if isKey(cache,key),f=records(cache(key)).f;return;end
        [P,G,why]=ga_geometry(x,s.P0,c);
        if isempty(P)
            R=struct('geometry',G,'valid',false,'reason',why,'J',nan(1,6),'runs',[]);
        else
            R=ga_evaluate(s,P,G,c,policy);
        end
        if R.valid
            f=signed_cost(R);
            assert(all(f<penalty),'Penalty must dominate every feasible objective');
        else
            % A finite dominated penalty is for the solver only; invalid records
            % are explicitly removed before selecting or exporting a candidate.
            f=penalty*ones(1,nobj);
        end
        records(end+1)=struct('x',x,'R',R,'f',f);
        cache(key)=numel(records);
        if mod(numel(records),10)==0
            save(fullfile(outDir,'checkpoint.mat'),'records','solverRuns','cal','c','ref','-v7.3');
            fprintf('evaluated=%d feasible=%d\n',numel(records),nnz(arrayfun(@(v)v.R.valid,records)));
        end
    end
    function f=signed_cost(R)
        % Worst-case over both directions, for each actual objective sign.
        J=vertcat(R.runs.J);
        f=max(J(:,c.objectiveIndex).*reshape(c.objectiveSign,1,[]),[],1);
        assert(all(isfinite(f)));
    end
end
