function [CFAR_Amp_Mat, CFAR_Out_Struct, threshold_Vec, error_flg, Sum_Mat, N_Matrix] = ...
    MotionComp_CfarRangeDopplerOS(inputBuf, BeamNum, MTDChannel_Num, RangeCellNum, threshold, ~, clutterBins, notchHalfWidth, cfarCfg)
% MotionComp_CfarRangeDopplerOS  避开运动补偿静止杂波带的一维 OS-CFAR。
%
% 改进点：
%   1) 每个波束的 CFAR 参考窗都避开由船速和 heading 预测出的静止杂波抑制带；
%   2) 抑制带内默认不输出点迹，避免海杂波峰值偏移后仍被 CFAR 检出；
%   3) 参考单元不足时使用剔除强点后的全局背景噪声兜底。

if BeamNum ~= size(inputBuf, 1) || MTDChannel_Num ~= size(inputBuf, 2) || RangeCellNum ~= size(inputBuf, 3)
    error_flg = 1;
    CFAR_Amp_Mat = [];
    CFAR_Out_Struct.SpotNum = 0;
    threshold_Vec = [];
    Sum_Mat = [];
    N_Matrix = [];
    return;
end
error_flg = 0;

refNum = cfarCfg.RefCellNum;
guardNum = cfarCfg.GuardCellNum;
orderRate = cfarCfg.OrderRate;
minRefNum = cfarCfg.MinRefCellNum;
noiseTrimRate = cfarCfg.NoiseTrimRate;
globalNoiseScale = cfarCfg.GlobalNoiseScale;

CFAR_Amp_Mat = false(BeamNum, MTDChannel_Num, RangeCellNum);
thresholdCube = zeros(BeamNum, MTDChannel_Num, RangeCellNum);
N_Matrix = zeros(BeamNum, RangeCellNum);

for beamId = 1:BeamNum
    cfarMat = squeeze(inputBuf(beamId, :, :));
    clutterMask = false(1, MTDChannel_Num);
    centerBin = clutterBins(min(beamId, numel(clutterBins)));
    notchStart = max(1, centerBin - notchHalfWidth);
    notchEnd = min(MTDChannel_Num, centerBin + notchHalfWidth);
    clutterMask(notchStart:notchEnd) = true;

    for rangeCnt = 1:RangeCellNum
        columnPower = cfarMat(:, rangeCnt).';
        backgroundIdx = ~clutterMask & isfinite(columnPower) & columnPower > 0;
        background = sort(columnPower(backgroundIdx));
        if isempty(background)
            globalNoise = eps;
        else
            trimN = max(1, floor(numel(background) * noiseTrimRate));
            globalNoise = mean(background(1:trimN));
        end
        N_Matrix(beamId, rangeCnt) = globalNoise;

        for dopplerCnt = 1:MTDChannel_Num
            if cfarCfg.MaskStaticClutter && clutterMask(dopplerCnt)
                thresholdCube(beamId, dopplerCnt, rangeCnt) = inf;
                continue;
            end

            leftIdx = dopplerCnt - guardNum - refNum : dopplerCnt - guardNum - 1;
            rightIdx = dopplerCnt + guardNum + 1 : dopplerCnt + guardNum + refNum;
            refIdx = [leftIdx rightIdx];
            refIdx = refIdx(refIdx >= 1 & refIdx <= MTDChannel_Num);
            refIdx = refIdx(~clutterMask(refIdx));
            refVals = columnPower(refIdx);
            refVals = refVals(isfinite(refVals) & refVals > 0);

            if numel(refVals) < minRefNum
                noisePower = globalNoise * globalNoiseScale;
            else
                refVals = sort(refVals);
                orderIdx = min(numel(refVals), max(1, round(orderRate * numel(refVals))));
                noisePower = max(refVals(orderIdx), globalNoise * globalNoiseScale);
            end

            thresholdValue = noisePower * threshold;
            thresholdCube(beamId, dopplerCnt, rangeCnt) = thresholdValue;
            CFAR_Amp_Mat(beamId, dopplerCnt, rangeCnt) = columnPower(dopplerCnt) > thresholdValue;
        end
    end
end

Sum_Mat = squeeze(sum(CFAR_Amp_Mat, 1));
[dopp_i, range_j] = ind2sub(size(Sum_Mat), find(Sum_Mat > 0));
CFAR_Amp_Mat = double(CFAR_Amp_Mat) .* inputBuf;
threshold_Vec = squeeze(mean(mean(thresholdCube, 1), 2)).';
threshold_Vec(~isfinite(threshold_Vec)) = mean(threshold_Vec(isfinite(threshold_Vec)));
if isempty(threshold_Vec) || all(~isfinite(threshold_Vec))
    threshold_Vec = ones(1, RangeCellNum) * threshold;
end

tempNum = length(dopp_i);
if tempNum > 0
    CFAR_Out_Struct.SpotNum = tempNum;
    CFAR_Out_Struct.SpotCoordinate = [dopp_i range_j];
    spotAmp = zeros(tempNum, BeamNum);
    for spotCnt = 1:tempNum
        spotAmp(spotCnt, :) = squeeze(CFAR_Amp_Mat(:, dopp_i(spotCnt), range_j(spotCnt)));
    end
    CFAR_Out_Struct.SpotAmp13beam = spotAmp;
else
    CFAR_Out_Struct.SpotNum = 0;
    CFAR_Out_Struct.SpotCoordinate = zeros(0, 2);
    CFAR_Out_Struct.SpotAmp13beam = zeros(0, BeamNum);
end
end
