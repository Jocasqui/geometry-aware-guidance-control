function out=process_vicon_capture(P,R,fs,map,cfg)
% Adapter for two already-imported MATLAB tables from the SAME Vicon capture.
% P/R can alternatively be file names of flat CSVs with one header row.
% Native Vicon multi-row headers: import separately with verified readtable options.
% map.pFrame, map.rFrame: exact names of common frame-counter columns.
% map.pCols and map.rCols: ordered cell array of exact variable names.
% No automatic inference of sample rate, units, rotation convention or calibration.
if ~istable(P), P=readtable(P,'VariableNamingRule','preserve'); end
if ~istable(R), R=readtable(R,'VariableNamingRule','preserve'); end
[t,p,a,frame]=vicon_align_frames(P{:,map.pFrame},P{:,map.pCols},R{:,map.rFrame},R{:,map.rCols},fs);
out=estimate_collective_thrust(t,p,a,cfg); out.frame=frame;
out.series=addvars(out.series,frame,'Before',1,'NewVariableNames','frame');
end
