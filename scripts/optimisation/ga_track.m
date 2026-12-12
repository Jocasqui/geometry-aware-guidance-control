function [W,isCurve]=ga_track(c,mirror)
% Closed stadium polyline in inertial XY; original LoS sees the waypoint matrix.
% Same geometry in both traversal directions (mirrored Y).
r=c.radius; L=c.straight; a=linspace(0,pi,c.arcSegments+1);
W=[[0;0],[L;0],[L+r*sin(a(2:end));r*(1-cos(a(2:end)))], ...
    [0;2*r],[-r*sin(a(2:end));r*(1+cos(a(2:end)))]];
W(:,end)=W(:,1); W(2,:)=mirror*W(2,:);
isCurve=[false true(1,c.arcSegments) false true(1,c.arcSegments)];
assert(size(W,2)==numel(isCurve)+1 && all(vecnorm(diff(W,1,2),2,1)>1e-8));
end
