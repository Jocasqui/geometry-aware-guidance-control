function keep=ga_nondominated(F)
% Exact Pareto filtering for finite minimisation objectives.
assert(ismatrix(F)&&all(isfinite(F(:))));
keep=true(size(F,1),1);
for i=1:size(F,1)
    keep(i)=~any(all(F<=F(i,:),2)&any(F<F(i,:),2));
end
end
