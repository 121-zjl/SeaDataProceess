function [azCorrected_deg, elCorrected_deg, info] = MotionComp_AttitudeCorrectAngles(azBody_deg, elBody_deg, motionNow, motionCfg)
% MotionComp_AttitudeCorrectAngles  用 roll/pitch 把雷达测角修正到船体水平坐标系。
%
% 角度定义：
%   azBody_deg 为雷达/船体坐标系下的方位角，正前方为 0 度，右侧为正。
%   elBody_deg 为雷达/船体坐标系下的俯仰角，向上为正。
%   roll 为横滚角，默认按“右舷下沉为正”理解。
%   pitch 为纵摇角，默认按“船头上仰为正”理解。
%
% 若实测真值文件的 roll/pitch 符号定义相反，可在配置中修改：
%   config.MotionComp.RollSign = -1;
%   config.MotionComp.PitchSign = -1;

if nargin < 4 || isempty(motionCfg)
    motionCfg = struct();
end

inputSize = size(azBody_deg);
azBody = double(azBody_deg(:).');
elBody = double(elBody_deg(:).');
if isscalar(elBody)
    elBody = repmat(elBody, size(azBody));
end

[rollRawDeg, hasRoll] = localMotionAngle(motionNow, 'roll', 'hasRoll');
[pitchRawDeg, hasPitch] = localMotionAngle(motionNow, 'pitch', 'hasPitch');
enableComp = localCfgValue(motionCfg, 'EnableAttitudeCompensation', true);
rollUsedDeg = localCfgValue(motionCfg, 'RollSign', 1) * rollRawDeg;
pitchUsedDeg = localCfgValue(motionCfg, 'PitchSign', 1) * pitchRawDeg;

if ~enableComp || (~hasRoll && ~hasPitch)
    azCorrected = azBody;
    elCorrected = elBody;
else
    [azCorrected, elCorrected] = localRotateBodyLosToLevel(azBody, elBody, rollUsedDeg, pitchUsedDeg);
end

azCorrected_deg = reshape(azCorrected, inputSize);
elCorrected_deg = reshape(elCorrected, inputSize);

info.enabled = enableComp;
info.hasRoll = hasRoll;
info.hasPitch = hasPitch;
info.rollRawDeg = rollRawDeg;
info.pitchRawDeg = pitchRawDeg;
info.rollUsedDeg = rollUsedDeg;
info.pitchUsedDeg = pitchUsedDeg;
end

function [angleDeg, hasAngle] = localMotionAngle(motionNow, fieldName, flagName)
angleDeg = 0;
hasAngle = false;
if isstruct(motionNow) && isfield(motionNow, flagName)
    hasAngle = motionNow.(flagName);
end
if isstruct(motionNow) && isfield(motionNow, fieldName) && ~isempty(motionNow.(fieldName))
    angleDeg = motionNow.(fieldName);
    hasAngle = hasAngle && isfinite(angleDeg);
end
if ~isfinite(angleDeg)
    angleDeg = 0;
    hasAngle = false;
end
end

function value = localCfgValue(cfg, fieldName, defaultValue)
if isstruct(cfg) && isfield(cfg, fieldName) && ~isempty(cfg.(fieldName))
    value = cfg.(fieldName);
else
    value = defaultValue;
end
end

function [azLevel, elLevel] = localRotateBodyLosToLevel(azBody, elBody, rollDeg, pitchDeg)
% 使用右-前-上坐标：x 右、y 前、z 上。
% 先按 pitch 绕右轴旋转，再按 roll 绕前轴旋转，把船体坐标视线转到水平坐标。
xBody = cosd(elBody) .* sind(azBody);
yBody = cosd(elBody) .* cosd(azBody);
zBody = sind(elBody);

cp = cosd(pitchDeg);
sp = sind(pitchDeg);
cr = cosd(rollDeg);
sr = sind(rollDeg);

xPitch = xBody;
yPitch = cp .* yBody - sp .* zBody;
zPitch = sp .* yBody + cp .* zBody;

xLevel = cr .* xPitch + sr .* zPitch;
yLevel = yPitch;
zLevel = -sr .* xPitch + cr .* zPitch;

azLevel = atan2d(xLevel, yLevel);
elLevel = atan2d(zLevel, hypot(xLevel, yLevel));
end
