function test_ga_geometry()
% Pure MATLAB + Control System Toolbox; no Simulink or hardware.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'dynamics'),fullfile(root,'linearization'));
c=ga_config(); c.motorPermutation=1:4;
P0=struct('g',9.81,'J',eye(3)*.002,'kM',.012,'spins',[1;-1;1;-1], ...
    'Dv',diag([.035 .035 .045]),'Domega',diag([.00035 .00035 .00025]), ...
    'T_max',1.8639*ones(4,1));
[P,G,why]=ga_geometry(c.baselineDesign,P0,c);
assert(why=="" && ~isempty(P));
assert(abs(P.m-.3068)<1e-9);
assert(norm(P.M*P.T_hover-[P.m*P.g;0;0;0])<1e-10);
assert(norm(NonlinearModel2_core(zeros(9,1),P.T_hover,P),inf)<1e-8);
assert(norm(P.J-P.J.','fro')<1e-12);
assert(G.min_motor_distance_m>.130);
[bad,~,why]=ga_geometry([.10 .10 65 65 .06 .04 .018],P0,c);
assert(isempty(bad) && why~="");
S=ga_prepare(P,c); assert(S.stable);
assert(norm(S.E+eye(9),'fro')<1e-12);
c.motorPermutation=[2 1 4 3]; [Q,~,why]=ga_geometry(c.baselineDesign,P0,c);
assert(why=="" && norm(Q.r2-P.r1)<1e-12);
disp('GEOMETRY_CORE_TRIM_TESTS_PASS');
end
