function [clutterBins, info] = MotionComp_CalcStaticClutterBins(Para, dbfAngleH, motionNow, dopplerNum, motionCfg)
% MotionComp_CalcStaticClutterBins  由船速预测每个波束的静止杂波 Doppler bin。
%
% NED 坐标：north/east/down；方位角以正北为 0 度，顺时针为正。
% 对静止海面/岸线散射，LOS 速度由 -dot(v_ship, u_los) 给出。

c = 3e8;
lambda = c / (Para.f0 * 1e6);
pri_s = Para.PRI * 1e-6;
centerBin = floor(dopplerNum / 2) + 1;
beamNum = Para.Beam_Num;

dbfAngleH = dbfAngleH(:).';
if numel(dbfAngleH) < beamNum
    dbfAngleH = linspace(min(dbfAngleH), max(dbfAngleH), beamNum);
else
    dbfAngleH = dbfAngleH(1:beamNum);
end

platformHeadingDeg = 0;
if isstruct(motionNow) && isfield(motionNow, 'hasHeading') && motionNow.hasHeading
    if isfield(motionNow, 'heading')
        platformHeadingDeg = motionNow.heading;
    end
end
azBodyRelDeg = motionCfg.RadarBoresightAzimuthDeg + dbfAngleH;
elBodyDeg = motionCfg.RadarBoresightElevationDeg + motionCfg.VerticalAngleDeg;
if isscalar(elBodyDeg)
    elBodyDeg = repmat(elBodyDeg, 1, beamNum);
end
[azRelDeg, elDeg, attitudeInfo] = MotionComp_AttitudeCorrectAngles( ...
    azBodyRelDeg, elBodyDeg, motionNow, motionCfg);
azDeg = platformHeadingDeg + azRelDeg;

uNorth = cosd(elDeg) .* cosd(azDeg);
uEast = cosd(elDeg) .* sind(azDeg);
uDown = -sind(elDeg);
vShip = [motionNow.v_north; motionNow.v_east; motionNow.v_down];
vStaticLos_mps = -(uNorth * vShip(1) + uEast * vShip(2) + uDown * vShip(3));
fdHz = 2 * vStaticLos_mps / lambda;
binOffset = motionCfg.DopplerSign * fdHz * pri_s * dopplerNum;
clutterBins = round(centerBin + binOffset);
clutterBins = min(max(clutterBins, 1), dopplerNum);

velocityAxis = -(((1:dopplerNum) - dopplerNum / 2) * c / (Para.f0 * 1e6) / pri_s / dopplerNum / 2);
info.centerBin = centerBin;
info.platformHeadingDeg = platformHeadingDeg;
info.rollDeg = attitudeInfo.rollUsedDeg;
info.pitchDeg = attitudeInfo.pitchUsedDeg;
info.beamAzimuthBodyDeg = azBodyRelDeg;
info.beamElevationBodyDeg = elBodyDeg;
info.beamAzimuthRelDeg = azRelDeg;
info.beamAzimuthDeg = azDeg;
info.beamElevationDeg = elDeg;
info.attitudeInfo = attitudeInfo;
info.vStaticLos_mps = vStaticLos_mps;
info.fdHz = fdHz;
info.binOffset = binOffset;
info.clutterBins = clutterBins;
info.staticVelocityByBeam_mps = velocityAxis(clutterBins);
end
