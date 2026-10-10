function [frequency, amplitude, info] = imu_amplitude_spectrum(time, values)
% One-sided amplitude DFT, using actual timestamps rather than nominal IMU ODR.
% Columns of values share a grid/window; no interpolation across invalid rows
% or gaps longer than three median time steps. Select the longest valid run.
frequency = []; amplitude = []; info = struct();
time = time(:);
assert(size(values,1) == numel(time), 'Time/value size mismatch.');
if numel(time) < 4, return; end
delta = diff(time);
positive = delta(isfinite(delta) & delta > 0);
if isempty(positive), return; end
gapLimit = 3*median(positive);
valid = isfinite(time) & all(isfinite(values),2);
bestStart = 0; bestEnd = 0; runStart = 0;
for i = 1:numel(time)
    if ~valid(i)
        runStart = 0;
        continue;
    end
    if runStart == 0
        runStart = i;
    elseif time(i) <= time(i-1) || time(i)-time(i-1) > gapLimit
        runStart = i;
    end
    if i-runStart+1 > bestEnd-bestStart+1 || bestStart == 0
        bestStart = runStart; bestEnd = i;
    end
end
if bestStart == 0 || bestEnd-bestStart+1 < 4, return; end
rows = bestStart:bestEnd;
t = time(rows);
n = numel(t);
uniformTime = linspace(t(1),t(end),n).';
sampleRate = (n-1)/(t(end)-t(1));
uniformValues = interp1(t,values(rows,:),uniformTime,'linear');
uniformValues = uniformValues-mean(uniformValues,1);
% Periodic Hann, implemented without Signal Processing Toolbox.
window = 0.5-0.5*cos(2*pi*(0:n-1)'/n);
transform = fft(uniformValues.*window,[],1);
amplitude = abs(transform(1:floor(n/2)+1,:))/sum(window);
if mod(n,2) == 0
    amplitude(2:end-1,:) = 2*amplitude(2:end-1,:);
else
    amplitude(2:end,:) = 2*amplitude(2:end,:);
end
frequency = (0:floor(n/2))'*sampleRate/n;
info = struct('sampleRate',sampleRate,'resolution',sampleRate/n, ...
    'startTime',t(1),'endTime',t(end),'sampleCount',n);
end
