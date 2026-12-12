function ga_export(G,R,F,X,k,c,outDir)
% Draw the actual computed motor centres; no arbitrary rendered geometry.
% Body +X points forward. This is a geometric sketch, not a CAD deliverable.
d=struct('status',"EXPLORATORY_SIMULINK_ONLY",'geometry',G, ...
    'performance',R,'objectiveIndex',c.objectiveIndex,'objectiveSign',c.objectiveSign, ...
    'selection',"normalised Euclidean distance to observed ideal");
fid=fopen(fullfile(outDir,'candidate.json'),'w'); assert(fid>=0);
g=onCleanup(@()fclose(fid)); fprintf(fid,'%s',jsonencode(d,'PrettyPrint',true));clear g
writematrix([X F],fullfile(outDir,'pareto.csv'));
r=G.motor_xyz_m*1000; rc=G.central_cg_m*1000; x=G.x;
fig=figure('Visible','off','Color','w'); closeFig=onCleanup(@()close(fig));
ax=axes(fig); hold(ax,'on'); D=G.prop_diameter_m*1000;
for i=1:4
    plot(ax,[0 r(i,2)],[0 r(i,1)],'LineWidth',5,'Color',[.1 .4 .55]);
    rectangle(ax,'Position',[r(i,2)-D/2 r(i,1)-D/2 D D], ...
        'Curvature',[1 1],'EdgeColor',[.1 .4 .55]);
    plot(ax,r(i,2),r(i,1),'o','MarkerFaceColor',[.1 .4 .55]);
    text(ax,r(i,2),r(i,1)+8,sprintf('M%d',c.motorPermutation(i)), ...
        'HorizontalAlignment','center');
end
rectangle(ax,'Position',[rc(2)-x(6)*500 rc(1)-x(5)*500 x(6)*1000 x(5)*1000], ...
    'FaceColor',[.85 .7 .35],'EdgeColor',[.55 .4 .1]);
plot(ax,0,0,'k+','LineWidth',2,'MarkerSize',10);
axis(ax,'equal'); grid(ax,'on'); xlabel(ax,'Body Y (mm)'); ylabel(ax,'Body X (mm) — forward');
title(ax,sprintf('Pareto candidate %d | %.1f g | exploratory model',k,G.mass_kg*1000));
exportgraphics(fig,fullfile(outDir,'candidate.png'),'Resolution',180);
end
