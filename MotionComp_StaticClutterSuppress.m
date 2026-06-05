function [MTI_result, staticMask] = MotionComp_StaticClutterSuppress(RD_result, clutterBins, notchHalfWidth, method)
% MotionComp_StaticClutterSuppress  围绕预测静止杂波中心抑制 RD 数据。
%
% 与传统固定零多普勒置零不同，这里每个波束使用自己的 clutterBins。

if nargin < 4 || isempty(method)
    method = 'zero';
end

[beamNum, dopplerNum, ~] = size(RD_result);
MTI_result = RD_result;
staticMask = false(beamNum, dopplerNum);

for beamCnt = 1:beamNum
    centerBin = clutterBins(min(beamCnt, numel(clutterBins)));
    notchStart = max(1, centerBin - notchHalfWidth);
    notchEnd = min(dopplerNum, centerBin + notchHalfWidth);
    staticMask(beamCnt, notchStart:notchEnd) = true;
    if strcmpi(method, 'zero')
        MTI_result(beamCnt, notchStart:notchEnd, :) = 0;
    else
        error('未知静止杂波抑制方法: %s', method);
    end
end
end
