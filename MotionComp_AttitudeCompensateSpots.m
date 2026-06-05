function [Spot_Out_Struct, attitudeInfo] = MotionComp_AttitudeCompensateSpots(Spot_Out_Struct, motionNow, motionCfg)
% MotionComp_AttitudeCompensateSpots  用当前 CPI 的 roll/pitch 修正点迹方位和俯仰。
%
% 输出字段：
%   angleRaw / elevationRaw         修正前的雷达坐标测角。
%   angle / elevation               修正后的水平坐标方位和俯仰。
%   angleCorrected / elevationCorrected  与 angle/elevation 相同，便于调试查看。

attitudeInfo = struct('enabled', false, 'hasRoll', false, 'hasPitch', false, ...
    'rollRawDeg', 0, 'pitchRawDeg', 0, 'rollUsedDeg', 0, 'pitchUsedDeg', 0);

if ~isfield(Spot_Out_Struct, 'SpotNum') || Spot_Out_Struct.SpotNum <= 0
    return;
end

n = Spot_Out_Struct.SpotNum;
azRaw = localSpotVector(Spot_Out_Struct, 'angle', n, nan);
azBody = azRaw + localCfgValue(motionCfg, 'RadarBoresightAzimuthDeg', 0);
elRaw = localSpotElevation(Spot_Out_Struct, n, motionCfg);

[azCorrected, elCorrected, attitudeInfo] = MotionComp_AttitudeCorrectAngles( ...
    azBody, elRaw, motionNow, motionCfg);

Spot_Out_Struct.angleRaw(1:n) = azRaw;
Spot_Out_Struct.angleBodyRaw(1:n) = azBody;
Spot_Out_Struct.elevationRaw(1:n) = elRaw;
Spot_Out_Struct.angle(1:n) = azCorrected;
Spot_Out_Struct.elevation(1:n) = elCorrected;
Spot_Out_Struct.angleCorrected(1:n) = azCorrected;
Spot_Out_Struct.elevationCorrected(1:n) = elCorrected;
Spot_Out_Struct.rollCompDeg(1:n) = attitudeInfo.rollUsedDeg;
Spot_Out_Struct.pitchCompDeg(1:n) = attitudeInfo.pitchUsedDeg;
Spot_Out_Struct.attitudeCompensated = attitudeInfo.enabled && ...
    (attitudeInfo.hasRoll || attitudeInfo.hasPitch);
end

function value = localCfgValue(cfg, fieldName, defaultValue)
if isstruct(cfg) && isfield(cfg, fieldName) && ~isempty(cfg.(fieldName))
    value = cfg.(fieldName);
else
    value = defaultValue;
end
end

function values = localSpotVector(spotOut, fieldName, n, defaultValue)
values = repmat(defaultValue, 1, n);
if ~isfield(spotOut, fieldName) || isempty(spotOut.(fieldName))
    return;
end
raw = spotOut.(fieldName);
if isscalar(raw)
    values(:) = raw;
else
    raw = raw(:).';
    values(1:min(n, numel(raw))) = raw(1:min(n, numel(raw)));
end
end

function elRaw = localSpotElevation(spotOut, n, motionCfg)
if isfield(spotOut, 'elevation') && ~isempty(spotOut.elevation)
    elRaw = localSpotVector(spotOut, 'elevation', n, nan);
elseif isfield(spotOut, 'elevation_deg') && ~isempty(spotOut.elevation_deg)
    elRaw = localSpotVector(spotOut, 'elevation_deg', n, nan);
else
    el0 = 0;
    if isstruct(motionCfg) && isfield(motionCfg, 'RadarBoresightElevationDeg')
        el0 = el0 + motionCfg.RadarBoresightElevationDeg;
    end
    if isstruct(motionCfg) && isfield(motionCfg, 'VerticalAngleDeg')
        el0 = el0 + motionCfg.VerticalAngleDeg;
    end
    elRaw = repmat(el0, 1, n);
end
end
