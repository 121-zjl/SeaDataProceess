function [Detect_Result, Debug, Track_Result, TrackDebug] = MotionComp_Batch_NoUI(config)
% MotionComp_Batch_NoUI  无 UI 的船载雷达目标检测与识别批处理主程序。
%
% 处理流程：
%   1) 读取配置、DBF 标定和船速时间序列；
%   2) 从 dat 帧头读取首帧 GPS 时间，按 PRI 递推每个 CPI 的毫秒时间，并施加雷达时钟修正；
%   3) 读取 IQ 数据，完成通道校正、DBF、脉冲压缩和 MTD；
%   4) 将船速投影到每个方位波束 LOS，预测静止海杂波 Doppler 偏移；
%   5) 围绕预测 Doppler 中心进行静止目标/海杂波抑制；
%   6) CFAR 参考窗避开预测静止杂波带，减少零多普勒偏移导致的误检；
%   7) 方位估计、点迹凝聚、微多普勒特征、ATR 和多目标跟踪，并保存结果和调试图片。

if nargin < 1 || isempty(config)
    config = MotionComp_DefaultConfig();
else
    config = localMergeStruct(MotionComp_DefaultConfig(), config);
end

Para = config.Para;
rangeSeg = config.RangeSegmentIndex;
if rangeSeg < 1 || rangeSeg > numel(Para.Acc_Frame_Num) || Para.Acc_Frame_Num(rangeSeg) <= 0
    error('RangeSegmentIndex 无效，请检查 config.RangeSegmentIndex 和 Para.Acc_Frame_Num。');
end
if Para.Acc_Method(rangeSeg) ~= 1
    error('非 UI 新版当前实现 MTD 流程。请将 Para.Acc_Method(%d) 设为 1。', rangeSeg);
end

[DBF_coef, DBF_angle_h, DBF_angle_v, slope_ratio_h, cross_angle_h] = localLoadCalibration(config.CalibrationDir);
DBF_coef = conj(DBF_coef);               % 原代码高本振处理：DBF 相位取反
Para.Beam_Num = 16;
Para.Beam_Num_h = length(DBF_angle_h);
Para.Beam_Num_v = length(DBF_angle_v);
Para = localBuildPulseCompression(Para, config.OneSegmentLength);

motion = MotionComp_LoadShipVelocity(config.MotionFile);
datFiles = localListDatFiles(config);
Detect_Result.Range_Segment = [];
Detect_Result.Acc_Frame_Num = [];
Detect_Result.Acc_Method = [];
Detect_Result.FileName = {};
Detect_Result.FrameStartPulse = [];
Detect_Result.FrameTime_ms = [];
Detect_Result.FrameTime_s = [];
Detect_Result.RadarTimeCorrection_ms = localRadarTimeCorrectionMs(config);
Detect_Result.Motion = {};
Detect_Result.Spot_Out_Struct = {};
Detect_Result.FigureFile = {};
Detect_Result.CfarFigureFile = {};
Detect_Result.SpotFigureFile = {};

Debug = struct([]);
Track_Result = [];
TrackDebug = struct([]);
debugCnt = 0;
resultCnt = 0;
maxSpotNum = 1000;
rangeStartKm = localRangeStartKm(Para, rangeSeg);
accFrameNum = Para.Acc_Frame_Num(rangeSeg);
oneSegmentLength = config.OneSegmentLength;
figureDir = localResolveFigureDir(config);

if mod(accFrameNum, oneSegmentLength) ~= 0
    error('Acc_Frame_Num(%d) 必须是 OneSegmentLength 的整数倍，当前为 %d 和 %d。', ...
        rangeSeg, accFrameNum, oneSegmentLength);
end

if config.Verbose
    fprintf('MotionComp_Batch_NoUI: found %d dat files.\n', numel(datFiles));
end

for fileCnt = 1:numel(datFiles)
    filename = fullfile(datFiles(fileCnt).folder, datFiles(fileCnt).name);
    frameCount = MotionComp_ReadFrameGpsTime(filename, Para, config.Dat, 'count');
    if frameCount < accFrameNum
        if config.Verbose
            fprintf('Skip %s: only %d frames, need %d.\n', datFiles(fileCnt).name, frameCount, accFrameNum);
        end
        continue;
    end

    frameTimeTable = MotionComp_ReadFrameGpsTime(filename, Para, config.Dat, 1:frameCount);
    [fileBaseTime_ms, fileBaseFrameIndex] = localFileTimeBase(frameTimeTable);
    cpiStartList = 1:accFrameNum:(frameCount - accFrameNum + 1);
    if config.Verbose
        fprintf('Processing %s: %d frames, %d CPI blocks.\n', datFiles(fileCnt).name, frameCount, numel(cpiStartList));
    end

    for cpiCnt = 1:numel(cpiStartList)
        pulseStart = cpiStartList(cpiCnt);
        centerPulse = pulseStart + floor(accFrameNum / 2);
        if ~ismember('referenceTime_ms', frameTimeTable.Properties.VariableNames)
            error('dat 时间表中缺少 referenceTime_ms，请检查 MotionComp_ReadFrameGpsTime。');
        end
        frameTime_ms = localCpiTimeMs(config, frameTimeTable, centerPulse, pulseStart, ...
            fileBaseTime_ms, fileBaseFrameIndex, Para);
        frameTime_s = frameTime_ms / 1000;
        motionNow = MotionComp_MatchShipVelocity(motion, frameTime_ms);

        rangeIdx = Para.Start_Num(rangeSeg):Para.End_Num(rangeSeg);
        PC_result_valid = zeros(Para.Beam_Num, numel(rangeIdx), accFrameNum);
        segmentNum = accFrameNum / oneSegmentLength;
        for segmentCnt = 1:segmentNum
            segmentPulseStart = pulseStart + (segmentCnt - 1) * oneSegmentLength;
            rawArray = MotionComp_ReadSegmentDat(filename, segmentPulseStart, oneSegmentLength, Para, config.Dat);

            arrayData = zeros(Para.Cell_num, oneSegmentLength, Para.Frame_Length);
            arrayData(Para.Channel_seq, :, :) = rawArray(1:Para.Cell_num, :, :);
            compCoef = reshape(Para.Compensate_coef(1:Para.Cell_num), [], 1, 1);
            arrayData = bsxfun(@times, arrayData, compCoef);

            beamData = NB_DBF_64_16(Para, arrayData, oneSegmentLength, DBF_coef);
            pcResult = PC(Para, beamData, oneSegmentLength);
            pulseIdx = (segmentCnt - 1) * oneSegmentLength + (1:oneSegmentLength);
            PC_result_valid(:, :, pulseIdx) = pcResult(:, rangeIdx, :);
        end

        RD_result = MTD_Simple(PC_result_valid, accFrameNum, size(PC_result_valid, 2), Para);
        [clutterBins, staticInfo] = MotionComp_CalcStaticClutterBins( ...
            Para, DBF_angle_h, motionNow, accFrameNum, config.MotionComp);
        notchHalfWidth = max(round(accFrameNum * Para.Doppler_Off_Ratio(rangeSeg)), ...
            config.MotionComp.MinNotchHalfWidthBins) + config.MotionComp.NotchExtraBins;
        [MTI_result, staticMask] = MotionComp_StaticClutterSuppress( ...
            RD_result, clutterBins, notchHalfWidth, config.MotionComp.SuppressMethod);

        rangeCellNum = size(PC_result_valid, 2);
        groundClutter = zeros(Para.Beam_Num, rangeCellNum);
        for beamCnt = 1:Para.Beam_Num
            groundClutter(beamCnt, :) = abs(squeeze(RD_result(beamCnt, clutterBins(beamCnt), :))).^2;
        end

        MTI_power = abs(MTI_result).^2;
        [cfarAmp, cfarOut, thresholdVec, errorFlag, sumMat, noiseMatrix] = MotionComp_CfarRangeDopplerOS( ...
            MTI_power, Para.Beam_Num, accFrameNum, rangeCellNum, Para.CFAR_Threshold, ...
            Para, clutterBins, notchHalfWidth, config.CFAR);
        if errorFlag ~= 0
            warning('CFAR dimension check failed at %s CPI %d.', datFiles(fileCnt).name, cpiCnt);
            continue;
        end

        [azimuthOut, ~] = AzimuthEsti_Func_hecha_cosd_multi_target_amp_select( ...
            cfarOut, Para, DBF_angle_h, slope_ratio_h(2, :), cross_angle_h(2, :));
        [spotOut, dopplerSpectrum, ~, ~] = Spot_Func_Simple( ...
            cfarAmp, Para, azimuthOut, Para.Doppler_th, Para.Range_th, Para.Azimuth_th, ...
            accFrameNum, rangeStartKm, maxSpotNum, Para.Fs, noiseMatrix);
        [spotOut, attitudeInfo] = MotionComp_AttitudeCompensateSpots( ...
            spotOut, motionNow, config.MotionComp);
        groundVelocityBeamAngles = DBF_angle_h;
        if isfield(staticInfo, 'beamAzimuthRelDeg')
            groundVelocityBeamAngles = staticInfo.beamAzimuthRelDeg;
        end
        spotOut = MotionComp_AddGroundRelativeVelocity( ...
            spotOut, groundVelocityBeamAngles, staticInfo.staticVelocityByBeam_mps);

        if config.EnableRecognition
            [spotOut, dopplerSpectrumNew] = Doppler_spectrum_cancel_MTD(spotOut, dopplerSpectrum, Para);
            [feature, spotOut] = Feature_Extraction_new(spotOut, dopplerSpectrum, thresholdVec);
            spotOut = ATR(spotOut, feature, Para);
        else
            dopplerSpectrumNew = dopplerSpectrum;
            feature = [];
        end

        resultCnt = resultCnt + 1;
        Detect_Result.Range_Segment(resultCnt) = rangeSeg;
        Detect_Result.Acc_Frame_Num(resultCnt) = accFrameNum;
        Detect_Result.Acc_Method(resultCnt) = Para.Acc_Method(rangeSeg);
        Detect_Result.FileName{resultCnt} = filename;
        Detect_Result.FrameStartPulse(resultCnt) = pulseStart;
        Detect_Result.FrameTime_ms(resultCnt) = frameTime_ms;
        Detect_Result.FrameTime_s(resultCnt) = frameTime_s;
        Detect_Result.Motion{resultCnt} = motionNow;
        Detect_Result.Spot_Out_Struct{resultCnt} = spotOut;
        Detect_Result.FigureFile{resultCnt} = '';
        Detect_Result.CfarFigureFile{resultCnt} = '';
        Detect_Result.SpotFigureFile{resultCnt} = '';

        if localShouldSaveFigure(config, resultCnt)
            figureFile = localSaveCpiVisualization(figureDir, filename, resultCnt, ...
                frameTime_ms, motionNow, sumMat, spotOut, Para, rangeStartKm, accFrameNum);
            Detect_Result.FigureFile{resultCnt} = figureFile;
            Detect_Result.CfarFigureFile{resultCnt} = figureFile.CfarFile;
            Detect_Result.SpotFigureFile{resultCnt} = figureFile.SpotFile;
        end

        if config.SaveDebug
            debugCnt = debugCnt + 1;
            Debug(debugCnt).fileName = filename;
            Debug(debugCnt).pulseStart = pulseStart;
            Debug(debugCnt).frameTime_ms = frameTime_ms;
            Debug(debugCnt).frameTime_s = frameTime_s;
            Debug(debugCnt).radarTimeCorrection_ms = Detect_Result.RadarTimeCorrection_ms;
            Debug(debugCnt).motion = motionNow;
            Debug(debugCnt).platformHeadingDeg = staticInfo.platformHeadingDeg;
            Debug(debugCnt).beamAzimuthDeg = staticInfo.beamAzimuthDeg;
            Debug(debugCnt).beamElevationDeg = staticInfo.beamElevationDeg;
            Debug(debugCnt).attitudeInfo = attitudeInfo;
            Debug(debugCnt).clutterBins = clutterBins;
            Debug(debugCnt).staticVelocityByBeam_mps = staticInfo.staticVelocityByBeam_mps;
            Debug(debugCnt).staticMask = staticMask;
            Debug(debugCnt).cfarOut = cfarOut;
            Debug(debugCnt).sumMat = sumMat;
            Debug(debugCnt).spotOut = spotOut;
            Debug(debugCnt).figureFile = Detect_Result.FigureFile{resultCnt};
            Debug(debugCnt).thresholdVec = thresholdVec;
            Debug(debugCnt).feature = feature;
            Debug(debugCnt).dopplerSpectrum = dopplerSpectrumNew;
        end

        if config.Verbose
            fprintf('  CPI %d/%d: t=%.3f ms, nearest motion dt=%.3f ms, spots=%d.\n', ...
                cpiCnt, numel(cpiStartList), frameTime_ms, motionNow.timeDiff_ms, spotOut.SpotNum);
        end
    end
end

if localTrackingEnabled(config)
    [Track_Result, TrackDebug] = MotionComp_TrackDetections(Detect_Result, config);
    Detect_Result.Track_Result = Track_Result;
    if config.Verbose
        fprintf('Tracking finished, confirmed tracks: %d.\n', Track_Result.Summary.ConfirmedTrackNum);
        if isfield(Track_Result, 'FigureFile') && ~isempty(Track_Result.FigureFile)
            fprintf('Track figure saved to %s.\n', Track_Result.FigureFile);
        end
    end
else
    Detect_Result.Track_Result = [];
end

save(config.OutputMat, 'Detect_Result', 'Debug', 'Track_Result', 'TrackDebug', 'config', '-v7.3');
if config.Verbose
    fprintf('Saved result to %s, total CPI results: %d.\n', config.OutputMat, resultCnt);
    if localVisualizationEnabled(config) && ~isempty(figureDir)
        fprintf('Visualization figures saved to %s.\n', figureDir);
    end
end
end

function tf = localTrackingEnabled(config)
tf = isfield(config, 'Tracking') && isfield(config.Tracking, 'Enable') && config.Tracking.Enable;
end

function [baseTime_ms, baseFrameIndex] = localFileTimeBase(frameTimeTable)
% 取本 dat 文件第一个有效 GPS 毫秒时间，作为 PRI 递推的时间基准。
valid = isfinite(frameTimeTable.referenceTime_ms);
if any(valid)
    firstIdx = find(valid, 1, 'first');
    baseTime_ms = frameTimeTable.referenceTime_ms(firstIdx);
    baseFrameIndex = frameTimeTable.frameIndex(firstIdx);
else
    baseTime_ms = nan;
    baseFrameIndex = 1;
end
end

function frameTime_ms = localCpiTimeMs(config, frameTimeTable, centerPulse, pulseStart, baseTime_ms, baseFrameIndex, Para)
% 帧头 GPS 字符串重复时，使用首帧 GPS 加 PRI 递推，保证相邻 CPI 间隔为 Acc_Frame_Num * PRI。
usePriTime = isfield(config, 'Time') && isfield(config.Time, 'UsePriBasedCpiTime') && ...
    config.Time.UsePriBasedCpiTime;
if usePriTime && isfinite(baseTime_ms)
    frameTime_ms = baseTime_ms + (pulseStart - baseFrameIndex) * Para.PRI / 1000;
else
    frameTime_ms = frameTimeTable.referenceTime_ms(centerPulse);
end
frameTime_ms = frameTime_ms + localRadarTimeCorrectionMs(config);
end

function correction_ms = localRadarTimeCorrectionMs(config)
% 雷达时钟相对真实船速时间的修正量；雷达慢填正值，雷达快填负值。
correction_ms = 0;
if isfield(config, 'Time') && isfield(config.Time, 'RadarTimeCorrection_ms') && ...
        ~isempty(config.Time.RadarTimeCorrection_ms)
    correction_ms = config.Time.RadarTimeCorrection_ms;
end
end

function tf = localVisualizationEnabled(config)
tf = isfield(config, 'Visualization') && isfield(config.Visualization, 'Enable') && ...
    config.Visualization.Enable;
end

function tf = localShouldSaveFigure(config, resultCnt)
tf = localVisualizationEnabled(config);
if tf && isfield(config.Visualization, 'MaxCpiFigures') && isfinite(config.Visualization.MaxCpiFigures)
    tf = resultCnt <= config.Visualization.MaxCpiFigures;
end
end

function figureDir = localResolveFigureDir(config)
% 自动把图片放到输出 mat 同名文件夹，便于一次运行对应一组图。
figureDir = '';
if ~localVisualizationEnabled(config)
    return;
end
if isfield(config.Visualization, 'OutputDir') && ~isempty(config.Visualization.OutputDir)
    figureDir = config.Visualization.OutputDir;
else
    [outDir, outName] = fileparts(config.OutputMat);
    figureDir = fullfile(outDir, [outName '_figures']);
end
if exist(figureDir, 'dir') ~= 7
    mkdir(figureDir);
end
end

function figureFile = localSaveCpiVisualization(figureDir, datFile, resultCnt, frameTime_ms, motionNow, sumMat, spotOut, Para, rangeStartKm, accFrameNum)
% 保存单个 CPI 的两张调试图：CFAR 后 RD 图、点迹距离-方位-速度图。
figureFile.CfarFile = '';
figureFile.SpotFile = '';
if isempty(figureDir)
    return;
end

try
    [~, datBase] = fileparts(datFile);
    safeBase = regexprep(datBase, '[^a-zA-Z0-9_\-]', '_');
    cfarFile = fullfile(figureDir, sprintf('%s_CPI_%04d_CFAR.png', safeBase, resultCnt));
    spotFile = fullfile(figureDir, sprintf('%s_CPI_%04d_Spot_RangeAzVelocity.png', safeBase, resultCnt));

    rangeCellNum = size(sumMat, 2);
    rangeAxisKm = rangeStartKm + (1:rangeCellNum) * 0.15 / Para.Fs;
    velocityAxis = localVelocityAxis(Para, accFrameNum);
    spotNum = localSpotNum(spotOut);

    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 820 620]);
    imagesc(rangeAxisKm, velocityAxis, sumMat);
    axis xy;
    xlabel('距离 / km');
    ylabel('径向速度 / (m/s)');
    title(sprintf('CFAR 后 RD 检测图  CPI %04d  t=%.3f ms', resultCnt, frameTime_ms));
    cb = colorbar;
    cb.Label.String = '检出波束数';
    grid on;
    localExportFigure(fig, cfarFile);
    close(fig);
    figureFile.CfarFile = cfarFile;

    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 820 620]);
    if spotNum > 0
        spotRange = spotOut.range(1:spotNum);
        spotAngle = spotOut.angle(1:spotNum);
        spotVelocity = localSpotVelocity(spotOut, spotNum);
        spotRange = spotRange(:);
        spotAngle = spotAngle(:);
        spotVelocity = spotVelocity(:);
        scatter(spotRange, spotAngle, 44, spotVelocity, 'filled');
        cb = colorbar;
        cb.Label.String = '速度 / (m/s)';
    else
        text(0.5, 0.5, '无凝聚点迹', 'Units', 'normalized', 'HorizontalAlignment', 'center');
    end
    xlabel('距离 / km');
    ylabel('方位角 / deg');
    title(sprintf('点迹距离-方位-速度  CPI %04d  点迹数=%d', resultCnt, spotNum));
    grid on;
    subtitleText = sprintf('heading=%.3f deg, nearest motion dt=%.3f ms', ...
        motionNow.heading, motionNow.timeDiff_ms);
    if exist('subtitle', 'file') == 2
        subtitle(subtitleText, 'Interpreter', 'none');
    end
    localExportFigure(fig, spotFile);
    close(fig);
    figureFile.SpotFile = spotFile;
catch ME
    if exist('fig', 'var') && isvalid(fig)
        close(fig);
    end
    warning('MotionComp:VisualizationSaveFailed', '保存 CPI 可视化图片失败: %s', ME.message);
    figureFile.CfarFile = '';
    figureFile.SpotFile = '';
end
end

function velocityAxis = localVelocityAxis(Para, dopplerNum)
c = 3e8;
lambda = c / (Para.f0 * 1e6);
pri_s = Para.PRI * 1e-6;
velocityAxis = -(((1:dopplerNum) - dopplerNum / 2) * lambda / pri_s / dopplerNum / 2);
end

function spotNum = localSpotNum(spotOut)
if isfield(spotOut, 'SpotNum')
    spotNum = max(0, spotOut.SpotNum);
else
    spotNum = 0;
end
if spotNum > 0 && isfield(spotOut, 'range')
    spotNum = min(spotNum, numel(spotOut.range));
end
if spotNum > 0 && isfield(spotOut, 'velocity')
    spotNum = min(spotNum, numel(spotOut.velocity));
end
if spotNum > 0 && isfield(spotOut, 'angle')
    spotNum = min(spotNum, numel(spotOut.angle));
end
end

function spotVelocity = localSpotVelocity(spotOut, spotNum)
% 可视化优先显示扣除静止杂波后的速度；没有该字段时显示原始径向速度。
if isfield(spotOut, 'velocityGround') && numel(spotOut.velocityGround) >= spotNum
    spotVelocity = spotOut.velocityGround(1:spotNum);
elseif isfield(spotOut, 'velocity') && numel(spotOut.velocity) >= spotNum
    spotVelocity = spotOut.velocity(1:spotNum);
else
    spotVelocity = zeros(1, spotNum);
end
end

function localExportFigure(fig, figureFile)
try
    exportgraphics(fig, figureFile, 'Resolution', 160);
catch
    saveas(fig, figureFile);
end
end

function [DBF_coef, DBF_angle_h, DBF_angle_v, slope_ratio_h, cross_angle_h] = localLoadCalibration(calibrationDir)
DBF_coef = localLoadMat(fullfile(calibrationDir, 'DBF_coef.mat'), 'DBF_coef');
DBF_angle_h = localLoadMat(fullfile(calibrationDir, 'DBF_angle_h.mat'), 'DBF_angle_h');
DBF_angle_v = localLoadMat(fullfile(calibrationDir, 'DBF_angle_v.mat'), 'DBF_angle_v');
slope_ratio_h = localLoadMat(fullfile(calibrationDir, 'slope_ratio_h.mat'), 'slope_ratio_h');
cross_angle_h = localLoadMat(fullfile(calibrationDir, 'cross_angle_h.mat'), 'cross_angle_h');
end

function value = localLoadMat(fileName, preferredName)
data = load(fileName);
if isfield(data, preferredName)
    value = data.(preferredName);
else
    names = fieldnames(data);
    value = data.(names{1});
end
end

function Para = localBuildPulseCompression(Para, oneSegmentLength)
j = sqrt(-1);
B = Para.Band_Width;
fs = Para.Fs;
T = Para.Pulse_Width;
K = B / T;
tLfm = -T/2 + 1/2/fs : 1/fs : T/2 - 1/2/fs;
lfmRef = exp(-j * pi * K * tLfm .^ 2);
win = hamming(length(lfmRef));
lfmRefWin = lfmRef .* win.';
lfmFftWin = fft(lfmRefWin, Para.Frame_Length);
Para.PCMatchMat = repmat(lfmFftWin, oneSegmentLength, 1);
Para.PCMatchMat_1 = repmat(fft(lfmRefWin, 1000), oneSegmentLength, 1);
end

function datFiles = localListDatFiles(config)
allFiles = dir(fullfile(config.DatPath, config.DatPattern));
[~, order] = sort({allFiles.name});
allFiles = allFiles(order);
firstIdx = max(1, config.DataFileStartIndex);
lastIdx = min(numel(allFiles), config.DataFileEndIndex);
if isempty(allFiles) || firstIdx > lastIdx
    datFiles = allFiles([]);
else
    datFiles = allFiles(firstIdx:lastIdx);
end
end

function rangeStartKm = localRangeStartKm(Para, rangeSeg)
if Para.Fs == 5
    if Para.Pulse_Width == 2
        rangeStartKm = Para.Start_Num(rangeSeg) / Para.Fs * 150 / 1000 - 49 / Para.Fs * 150 / 1000;
    elseif Para.Pulse_Width == 20
        rangeStartKm = Para.Start_Num(rangeSeg) / Para.Fs * 150 / 1000 - 135 / Para.Fs * 150 / 1000;
    elseif Para.Pulse_Width == 40
        rangeStartKm = Para.Start_Num(rangeSeg) / Para.Fs * 150 / 1000 - 232 / Para.Fs * 150 / 1000;
    else
        rangeStartKm = Para.Start_Num(rangeSeg) / Para.Fs * 150 / 1000;
    end
elseif Para.Fs == 10
    if Para.Pulse_Width == 2
        rangeStartKm = Para.Start_Num(rangeSeg) / Para.Fs * 150 / 1000 - 72 / Para.Fs * 150 / 1000;
    elseif Para.Pulse_Width == 12
        rangeStartKm = Para.Start_Num(rangeSeg) / Para.Fs * 150 / 1000 - 119 / Para.Fs * 150 / 1000;
    else
        rangeStartKm = Para.Start_Num(rangeSeg) / Para.Fs * 150 / 1000;
    end
else
    rangeStartKm = Para.Start_Num(rangeSeg) / Para.Fs * 150 / 1000;
end
end

function out = localMergeStruct(defaults, override)
out = defaults;
if ~isstruct(override)
    return;
end
names = fieldnames(override);
for k = 1:numel(names)
    name = names{k};
    if isfield(out, name) && isstruct(out.(name)) && isstruct(override.(name))
        out.(name) = localMergeStruct(out.(name), override.(name));
    else
        out.(name) = override.(name);
    end
end
end
