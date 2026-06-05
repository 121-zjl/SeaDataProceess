function Spot_Out_Struct = MotionComp_AddGroundRelativeVelocity(Spot_Out_Struct, dbfAngleH, staticVelocityByBeam_mps)
% MotionComp_AddGroundRelativeVelocity  给点迹附加扣除平台运动后的径向速度。
%
% Spot_Out_Struct.velocity 保留原始雷达径向速度；
% Spot_Out_Struct.velocityGround 为扣除静止杂波速度后的地固系近似径向速度。

if ~isfield(Spot_Out_Struct, 'SpotNum') || Spot_Out_Struct.SpotNum <= 0
    Spot_Out_Struct.staticClutterVelocity = 0;
    Spot_Out_Struct.velocityGround = 0;
    return;
end

beamAngles = dbfAngleH(:).';
staticVelocityByBeam_mps = staticVelocityByBeam_mps(:).';
if numel(beamAngles) ~= numel(staticVelocityByBeam_mps)
    n = min(numel(beamAngles), numel(staticVelocityByBeam_mps));
    beamAngles = beamAngles(1:n);
    staticVelocityByBeam_mps = staticVelocityByBeam_mps(1:n);
end
[beamAngles, sortIdx] = sort(beamAngles);
staticVelocityByBeam_mps = staticVelocityByBeam_mps(sortIdx);

spotAngle = Spot_Out_Struct.angle(1:Spot_Out_Struct.SpotNum);
if numel(beamAngles) >= 2
    staticAtSpot = interp1(beamAngles, staticVelocityByBeam_mps, spotAngle, 'linear', 'extrap');
else
    staticAtSpot = repmat(staticVelocityByBeam_mps(1), size(spotAngle));
end

Spot_Out_Struct.staticClutterVelocity(1:Spot_Out_Struct.SpotNum) = staticAtSpot;
Spot_Out_Struct.velocityGround(1:Spot_Out_Struct.SpotNum) = ...
    Spot_Out_Struct.velocity(1:Spot_Out_Struct.SpotNum) - staticAtSpot;
end
