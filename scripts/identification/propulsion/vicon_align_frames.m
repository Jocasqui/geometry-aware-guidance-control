function [t,p,att,frame] = vicon_align_frames(pFrame,p0,aFrame,a0,fs)
% Join P/R exports by a COMMON integer frame counter and documented Hz.
% No nearest-time guessing, no interpolation, no implicit unit conversion.
% For subframes use verified composite sample indices or actual timestamps.
pFrame=double(pFrame(:)); aFrame=double(aFrame(:));
assert(~isempty(pFrame)&&~isempty(aFrame)&&all(isfinite(pFrame))&&all(isfinite(aFrame)), 'Invalid frame keys.');
assert(all(pFrame==floor(pFrame))&&all(aFrame==floor(aFrame)), 'Frame keys must be integers.');
assert(numel(unique(pFrame))==numel(pFrame)&&numel(unique(aFrame))==numel(aFrame),'Duplicate frame key.');
assert(size(p0,1)==numel(pFrame)&&size(p0,2)==3&&size(a0,1)==numel(aFrame),'Input shape mismatch.');
assert(isscalar(fs)&&isfinite(fs)&&fs>0,'Sample rate must be positive Hz.');
frame=union(pFrame,aFrame); assert(any(ismember(pFrame,aFrame)),'No common frames; verify captures.');
p=nan(numel(frame),3); att=nan(numel(frame),size(a0,2));
[~,i]=ismember(pFrame,frame); p(i,:)=p0;
[~,i]=ismember(aFrame,frame); att(i,:)=a0;
t=(frame-frame(1))/fs;
end
