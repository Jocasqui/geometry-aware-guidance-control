function F=ga_ev_objective(theta,param)
% ev-MOGA supports a matrix of individuals and an additional parameter.
% This adapter deliberately does not maintain persistent global state.
if isvector(theta) && numel(theta)==param.nvars
    theta=reshape(theta,1,[]);
end
assert(size(theta,2)==param.nvars,'Unexpected ev-MOGA decision matrix');
F=zeros(size(theta,1),param.nobj);
for i=1:size(theta,1)
    f=param.evaluateFcn(theta(i,:));
    assert(numel(f)==param.nobj && all(isfinite(f(:))),'Invalid objective vector');
    F(i,:)=reshape(f,1,[]);
end
end
