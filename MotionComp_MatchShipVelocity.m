function motionNow = MotionComp_MatchShipVelocity(motion, queryTime_ms)
% MotionComp_MatchShipVelocity  用毫秒时间做最近邻船速/航向匹配。

motionNow.time_ms = queryTime_ms;
motionNow.time_s = queryTime_ms / 1000;
motionNow.motionTime_ms = nan;
motionNow.motionTime_s = nan;
motionNow.timeDiff_ms = inf;
motionNow.timeDiff_s = inf;
motionNow.index = nan;
motionNow.v_north = 0;
motionNow.v_east = 0;
motionNow.v_down = 0;
motionNow.heading = 0;
motionNow.roll = 0;
motionNow.pitch = 0;
motionNow.hasHeading = false;
motionNow.hasRoll = false;
motionNow.hasPitch = false;
motionNow.valid = false;

if nargin < 1 || ~isstruct(motion) || ~isfield(motion, 'valid') || ~motion.valid
    return;
end

if isfield(motion, 'time_ms') && ~isempty(motion.time_ms)
    motionTime = motion.time_ms;
else
    motionTime = motion.time_s * 1000;
end

[timeDiff, idx] = min(abs(motionTime - queryTime_ms));
motionNow.motionTime_ms = motionTime(idx);
motionNow.motionTime_s = motionNow.motionTime_ms / 1000;
motionNow.timeDiff_ms = timeDiff;
motionNow.timeDiff_s = timeDiff / 1000;
motionNow.index = idx;
motionNow.v_north = motion.v_north(idx);
motionNow.v_east = motion.v_east(idx);
motionNow.v_down = motion.v_down(idx);
if isfield(motion, 'heading') && numel(motion.heading) >= idx
    motionNow.heading = motion.heading(idx);
end
if isfield(motion, 'roll') && numel(motion.roll) >= idx
    motionNow.roll = motion.roll(idx);
end
if isfield(motion, 'pitch') && numel(motion.pitch) >= idx
    motionNow.pitch = motion.pitch(idx);
end
if isfield(motion, 'hasHeading')
    motionNow.hasHeading = motion.hasHeading;
end
if isfield(motion, 'hasRoll')
    motionNow.hasRoll = motion.hasRoll;
end
if isfield(motion, 'hasPitch')
    motionNow.hasPitch = motion.hasPitch;
end
motionNow.valid = true;
end
