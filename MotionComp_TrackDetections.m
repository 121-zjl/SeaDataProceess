function [Track_Result, TrackDebug] = MotionComp_TrackDetections(Detect_Result, config)
% MotionComp_TrackDetections  对点迹凝聚结果进行多目标跟踪。
%
% 输入：
%   Detect_Result.Spot_Out_Struct{k} 为第 k 个 CPI 的点迹凝聚结果。
%   Detect_Result.FrameTime_ms(k) 为第 k 个 CPI 的毫秒时间。
%
% 算法：
%   1) 把距离/方位点迹转换到雷达局部直角坐标；
%   2) 对已有航迹按恒速模型做 Kalman 预测；
%   3) 用距离门限和径向速度门限做最近邻关联；
%   4) 已关联航迹用量测更新，未关联点迹起始新航迹；
%   5) 连续丢失过多的航迹删除，命中次数足够的航迹输出为确认航迹。

defaultConfig = MotionComp_DefaultConfig();
if ~isfield(config, 'Tracking')
    config.Tracking = defaultConfig.Tracking;
else
    config.Tracking = localMergeStruct(defaultConfig.Tracking, config.Tracking);
end
if ~isfield(config, 'OutputMat') || isempty(config.OutputMat)
    config.OutputMat = fullfile(pwd, 'Track_Result.mat');
end
cfg = config.Tracking;
spotNum = numel(Detect_Result.Spot_Out_Struct);
activeTracks = localEmptyTrack();
finishedTracks = localEmptyTrack();
TrackDebug = repmat(localEmptyDebug(), 0, 1);
nextTrackId = 1;

for cpiIdx = 1:spotNum
    time_ms = Detect_Result.FrameTime_ms(cpiIdx);
    detections = localExtractDetections(Detect_Result, cpiIdx, cfg);
    activeTracks = localPredictTracks(activeTracks, time_ms, cfg);
    [pairs, unmatchedTrackIdx, unmatchedDetIdx] = localAssociateTracks(activeTracks, detections, cfg);

    pairTrackIds = [];
    pairDetectionIdx = [];
    if ~isempty(pairs)
        pairTrackIds = [activeTracks(pairs(:, 1)).id];
        pairDetectionIdx = [detections(pairs(:, 2)).detectionIndex];
    end

    updated = false(1, numel(activeTracks));
    for pairIdx = 1:size(pairs, 1)
        trackIdx = pairs(pairIdx, 1);
        detIdx = pairs(pairIdx, 2);
        activeTracks(trackIdx) = localUpdateTrack(activeTracks(trackIdx), detections(detIdx), cfg);
        updated(trackIdx) = true;
    end

    for k = 1:numel(unmatchedTrackIdx)
        trackIdx = unmatchedTrackIdx(k);
        if trackIdx <= numel(activeTracks) && ~updated(trackIdx)
            activeTracks(trackIdx) = localMarkMiss(activeTracks(trackIdx));
        end
    end

    for k = 1:numel(unmatchedDetIdx)
        detIdx = unmatchedDetIdx(k);
        activeTracks(end + 1) = localCreateTrack(nextTrackId, detections(detIdx), cfg); %#ok<AGROW>
        nextTrackId = nextTrackId + 1;
    end

    [activeTracks, expiredTracks] = localRemoveExpiredTracks(activeTracks, cfg);
    finishedTracks = localAppendTracks(finishedTracks, expiredTracks);

    TrackDebug(cpiIdx).time_ms = time_ms;
    TrackDebug(cpiIdx).detections = detections;
    TrackDebug(cpiIdx).pairTrackIds = pairTrackIds;
    TrackDebug(cpiIdx).pairDetectionIndices = pairDetectionIdx;
    TrackDebug(cpiIdx).activeTrackIds = [activeTracks.id];
end

allTracks = localAppendTracks(finishedTracks, activeTracks);
confirmedTracks = localSelectConfirmedTracks(allTracks, cfg);

Track_Result.Tracks = confirmedTracks;
Track_Result.AllTracks = allTracks;
Track_Result.Config = cfg;
Track_Result.Summary.ConfirmedTrackNum = numel(confirmedTracks);
Track_Result.Summary.AllTrackNum = numel(allTracks);
Track_Result.Summary.CpiNum = spotNum;
[Track_Result.FigureFile, Track_Result.FigureFiles] = localSaveTrackFigure(confirmedTracks, TrackDebug, config);
end

function tracks = localEmptyTrack()
tracks = struct('id', {}, 'state', {}, 'P', {}, 'age', {}, 'hits', {}, ...
    'misses', {}, 'confirmed', {}, 'lastTime_ms', {}, 'lastVelocity_mps', {}, ...
    'history', {});
end

function debug = localEmptyDebug()
debug.time_ms = [];
debug.detections = localEmptyDetection();
debug.pairTrackIds = [];
debug.pairDetectionIndices = [];
debug.activeTrackIds = [];
end

function detections = localEmptyDetection()
detections = struct('cpiIndex', {}, 'detectionIndex', {}, 'time_ms', {}, ...
    'range_km', {}, 'angle_deg', {}, 'x_m', {}, 'y_m', {}, ...
    'elevation_deg', {}, 'velocity_mps', {}, 'amp_dB', {});
end

function detections = localExtractDetections(Detect_Result, cpiIdx, cfg)
detections = localEmptyDetection();
spotOut = Detect_Result.Spot_Out_Struct{cpiIdx};
if ~isfield(spotOut, 'SpotNum') || spotOut.SpotNum <= 0
    return;
end

n = spotOut.SpotNum;
range_km = localSpotVector(spotOut, 'range', n, nan);
angle_deg = localSpotVector(spotOut, 'angle', n, nan);
elevation_deg = localSpotVector(spotOut, 'elevation', n, nan);
amp_dB = localSpotVector(spotOut, 'amp', n, nan);
if isfield(cfg, 'UseGroundVelocity') && cfg.UseGroundVelocity && isfield(spotOut, 'velocityGround')
    velocity_mps = localSpotVector(spotOut, 'velocityGround', n, nan);
else
    velocity_mps = localSpotVector(spotOut, 'velocity', n, nan);
end
isFalse = localSpotVector(spotOut, 'isFalse', n, 0);

for detIdx = 1:n
    if isfield(cfg, 'IgnoreFalseAtr') && cfg.IgnoreFalseAtr && isFalse(detIdx) > 0
        continue;
    end
    if ~isfinite(range_km(detIdx)) || range_km(detIdx) <= 0 || ~isfinite(angle_deg(detIdx))
        continue;
    end

    range_m = range_km(detIdx) * 1000;
    x_m = range_m * sind(angle_deg(detIdx)); % 横向坐标，右侧为正
    y_m = range_m * cosd(angle_deg(detIdx)); % 前向坐标，雷达正前方为正

    det.cpiIndex = cpiIdx;
    det.detectionIndex = detIdx;
    det.time_ms = Detect_Result.FrameTime_ms(cpiIdx);
    det.range_km = range_km(detIdx);
    det.angle_deg = angle_deg(detIdx);
    det.x_m = x_m;
    det.y_m = y_m;
    det.elevation_deg = elevation_deg(detIdx);
    det.velocity_mps = velocity_mps(detIdx);
    det.amp_dB = amp_dB(detIdx);
    detections(end + 1) = det; %#ok<AGROW>
end
end

function values = localSpotVector(spotOut, fieldName, n, defaultValue)
values = repmat(defaultValue, 1, n);
if ~isfield(spotOut, fieldName)
    return;
end
raw = spotOut.(fieldName);
if isempty(raw)
    return;
end
if isscalar(raw)
    values(:) = raw;
else
    raw = raw(:).';
    count = min(n, numel(raw));
    values(1:count) = raw(1:count);
end
end

function tracks = localPredictTracks(tracks, time_ms, cfg)
for k = 1:numel(tracks)
    dt = max(0, (time_ms - tracks(k).lastTime_ms) / 1000);
    [F, Q] = localMotionModel(dt, cfg);
    tracks(k).state = F * tracks(k).state;
    tracks(k).P = F * tracks(k).P * F' + Q;
    tracks(k).lastTime_ms = time_ms;
end
end

function [F, Q] = localMotionModel(dt, cfg)
F = [1 0 dt 0; 0 1 0 dt; 0 0 1 0; 0 0 0 1];
q = cfg.ProcessNoise_mps2 ^ 2;
Q = q * [dt^4/4 0 dt^3/2 0; 0 dt^4/4 0 dt^3/2; ...
    dt^3/2 0 dt^2 0; 0 dt^3/2 0 dt^2];
end

function [pairs, unmatchedTrackIdx, unmatchedDetIdx] = localAssociateTracks(tracks, detections, cfg)
trackNum = numel(tracks);
detNum = numel(detections);
pairs = zeros(0, 2);
unmatchedTrackIdx = 1:trackNum;
unmatchedDetIdx = 1:detNum;
if trackNum == 0 || detNum == 0
    return;
end

costMat = inf(trackNum, detNum);
for trackIdx = 1:trackNum
    predPos = tracks(trackIdx).state(1:2);
    for detIdx = 1:detNum
        measPos = [detections(detIdx).x_m; detections(detIdx).y_m];
        distance_m = norm(measPos - predPos);
        if distance_m > cfg.GateDistance_m
            continue;
        end

        velocityCost = 0;
        if isfinite(detections(detIdx).velocity_mps) && isfinite(tracks(trackIdx).lastVelocity_mps)
            velocityDiff = abs(detections(detIdx).velocity_mps - tracks(trackIdx).lastVelocity_mps);
            if velocityDiff > cfg.GateVelocity_mps
                continue;
            end
            velocityCost = cfg.VelocityCostWeight * velocityDiff / max(cfg.GateVelocity_mps, eps);
        end
        costMat(trackIdx, detIdx) = distance_m / cfg.GateDistance_m + velocityCost;
    end
end

[costValue, linearIdx] = sort(costMat(:), 'ascend');
assignedTrack = false(1, trackNum);
assignedDet = false(1, detNum);
for k = 1:numel(linearIdx)
    if ~isfinite(costValue(k))
        break;
    end
    [trackIdx, detIdx] = ind2sub(size(costMat), linearIdx(k));
    if assignedTrack(trackIdx) || assignedDet(detIdx)
        continue;
    end
    pairs(end + 1, :) = [trackIdx detIdx]; %#ok<AGROW>
    assignedTrack(trackIdx) = true;
    assignedDet(detIdx) = true;
end

unmatchedTrackIdx = find(~assignedTrack);
unmatchedDetIdx = find(~assignedDet);
end

function track = localCreateTrack(trackId, det, cfg)
radialVelocity = det.velocity_mps;
if ~isfinite(radialVelocity)
    radialVelocity = 0;
end
vx = radialVelocity * sind(det.angle_deg);
vy = radialVelocity * cosd(det.angle_deg);

track.id = trackId;
track.state = [det.x_m; det.y_m; vx; vy];
track.P = diag([cfg.MeasurementNoise_m^2, cfg.MeasurementNoise_m^2, ...
    cfg.InitialVelocityStd_mps^2, cfg.InitialVelocityStd_mps^2]);
track.age = 1;
track.hits = 1;
track.misses = 0;
track.confirmed = cfg.MinConfirmHits <= 1;
track.lastTime_ms = det.time_ms;
track.lastVelocity_mps = det.velocity_mps;
track.history = localEmptyHistory();
track = localAppendHistory(track, det);
end

function track = localUpdateTrack(track, det, cfg)
H = [1 0 0 0; 0 1 0 0];
R = eye(2) * cfg.MeasurementNoise_m^2;
z = [det.x_m; det.y_m];
innovation = z - H * track.state;
S = H * track.P * H' + R;
K = track.P * H' / S;
track.state = track.state + K * innovation;
track.P = (eye(4) - K * H) * track.P;
track.age = track.age + 1;
track.hits = track.hits + 1;
track.misses = 0;
track.confirmed = track.hits >= cfg.MinConfirmHits;
track.lastTime_ms = det.time_ms;
track.lastVelocity_mps = det.velocity_mps;
track = localAppendHistory(track, det);
end

function track = localMarkMiss(track)
track.age = track.age + 1;
track.misses = track.misses + 1;
end

function history = localEmptyHistory()
history.time_ms = [];
history.cpiIndex = [];
history.x_m = [];
history.y_m = [];
history.range_km = [];
history.angle_deg = [];
history.elevation_deg = [];
history.velocity_mps = [];
history.amp_dB = [];
history.detectionIndex = [];
end

function track = localAppendHistory(track, det)
idx = numel(track.history.time_ms) + 1;
track.history.time_ms(idx) = det.time_ms;
track.history.cpiIndex(idx) = det.cpiIndex;
track.history.x_m(idx) = det.x_m;
track.history.y_m(idx) = det.y_m;
track.history.range_km(idx) = det.range_km;
track.history.angle_deg(idx) = det.angle_deg;
track.history.elevation_deg(idx) = det.elevation_deg;
track.history.velocity_mps(idx) = det.velocity_mps;
track.history.amp_dB(idx) = det.amp_dB;
track.history.detectionIndex(idx) = det.detectionIndex;
end

function [activeTracks, expiredTracks] = localRemoveExpiredTracks(activeTracks, cfg)
expiredTracks = localEmptyTrack();
if isempty(activeTracks)
    return;
end
expired = [activeTracks.misses] > cfg.MaxMisses;
expiredTracks = activeTracks(expired);
activeTracks = activeTracks(~expired);
end

function out = localAppendTracks(a, b)
if isempty(a)
    out = b;
elseif isempty(b)
    out = a;
else
    out = [a b];
end
end

function confirmedTracks = localSelectConfirmedTracks(allTracks, cfg)
confirmedTracks = localEmptyTrack();
for k = 1:numel(allTracks)
    historyLen = numel(allTracks(k).history.time_ms);
    if allTracks(k).confirmed && allTracks(k).hits >= cfg.MinConfirmHits && historyLen >= cfg.MinTrackLength
        confirmedTracks(end + 1) = allTracks(k); %#ok<AGROW>
    end
end
end

function [figureFile, figureFiles] = localSaveTrackFigure(tracks, TrackDebug, config)
figureFile = '';
figureFiles = struct('Overview', '', 'SmallMultiples', '');
cfg = config.Tracking;
if ~isfield(cfg, 'SaveFigure') || ~cfg.SaveFigure
    return;
end

figureDir = localResolveTrackFigureDir(config);
if isempty(figureDir)
    return;
end
figureFile = fullfile(figureDir, 'Track_Result.png');
smallMultiplesFile = fullfile(figureDir, 'Track_Result_ByTrack.png');

try
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80 80 1180 760]);

    [detRange_km, detAngle_deg] = localCollectDebugDetections(TrackDebug);
    if ~isempty(detRange_km) && localGetCfg(cfg, 'PlotBackgroundDetections', true)
        bg = scatter(detRange_km, detAngle_deg, 8, [0.72 0.72 0.72], 'filled');
        localSetAlpha(bg, 0.22);
        hold on;
    else
        hold on;
    end
    colors = localTrackColors(max(1, numel(tracks)));
    allVelocity = localCollectTrackVelocity(tracks);
    if isempty(allVelocity) || all(~isfinite(allVelocity))
        allVelocity = 0;
    end
    labelIdx = localSelectLabelTrackIdx(tracks, cfg);
    for k = 1:numel(tracks)
        h = tracks(k).history;
        plot(h.range_km, h.angle_deg, '-', 'Color', colors(k, :), 'LineWidth', 1.8);
        velocityColor = h.velocity_mps(:);
        velocityColor(~isfinite(velocityColor)) = 0;
        scatter(h.range_km(:), h.angle_deg(:), 30, velocityColor, 'filled', ...
            'MarkerEdgeColor', colors(k, :));
        plot(h.range_km(1), h.angle_deg(1), 'o', 'Color', colors(k, :), ...
            'MarkerFaceColor', 'w', 'MarkerSize', 5, 'LineWidth', 1.2);
        plot(h.range_km(end), h.angle_deg(end), 's', 'Color', colors(k, :), ...
            'MarkerFaceColor', colors(k, :), 'MarkerSize', 5, 'LineWidth', 1.2);
        if ismember(k, labelIdx)
            text(h.range_km(end), h.angle_deg(end), sprintf(' T%d', tracks(k).id), ...
                'Color', colors(k, :), 'FontWeight', 'bold', 'FontSize', 8, ...
                'BackgroundColor', 'w', 'Margin', 1, 'Clipping', 'on');
        end
    end
    if ~isempty(tracks)
        cb = colorbar;
        cb.Label.String = '速度 / (m/s)';
        finiteVelocity = allVelocity(isfinite(allVelocity));
        if ~isempty(finiteVelocity) && max(finiteVelocity) > min(finiteVelocity)
            set(gca, 'CLim', [min(finiteVelocity), max(finiteVelocity)]);
        end
    else
        text(0.5, 0.5, '无确认航迹', 'Units', 'normalized', 'HorizontalAlignment', 'center');
    end
    xlabel('距离 / km');
    ylabel('方位角 / deg');
    title(sprintf('确认航迹距离-方位-速度总览：%d 条', numel(tracks)));
    grid on;
    localSetTrackAxis(tracks);

    localExportFigure(fig, figureFile);
    close(fig);
    figureFiles.Overview = figureFile;

    if localGetCfg(cfg, 'PlotSaveSmallMultiples', true) && ~isempty(tracks)
        localSaveTrackSmallMultiples(tracks, smallMultiplesFile);
        figureFiles.SmallMultiples = smallMultiplesFile;
    end
catch ME
    if exist('fig', 'var') && isvalid(fig)
        close(fig);
    end
    warning('MotionComp:TrackFigureSaveFailed', '保存航迹图失败: %s', ME.message);
    figureFile = '';
    figureFiles.Overview = '';
end
end

function value = localGetCfg(cfg, fieldName, defaultValue)
if isfield(cfg, fieldName) && ~isempty(cfg.(fieldName))
    value = cfg.(fieldName);
else
    value = defaultValue;
end
end

function colors = localTrackColors(trackNum)
if trackNum <= 7
    colors = lines(trackNum);
else
    colors = hsv(trackNum);
    colors = 0.82 * colors + 0.10;
end
end

function localSetAlpha(handleObj, alphaValue)
try
    handleObj.MarkerFaceAlpha = alphaValue;
    handleObj.MarkerEdgeAlpha = alphaValue;
catch
end
end

function labelIdx = localSelectLabelTrackIdx(tracks, cfg)
labelIdx = [];
if ~localGetCfg(cfg, 'PlotShowLabels', true) || isempty(tracks)
    return;
end
minLen = localGetCfg(cfg, 'PlotLabelMinTrackLength', 4);
maxLabels = localGetCfg(cfg, 'PlotMaxLabels', 18);
trackLen = arrayfun(@(x) numel(x.history.time_ms), tracks);
candidateIdx = find(trackLen >= minLen);
if isempty(candidateIdx)
    [~, order] = sort(trackLen, 'descend');
    labelIdx = order(1:min(numel(order), maxLabels));
else
    [~, order] = sort(trackLen(candidateIdx), 'descend');
    labelIdx = candidateIdx(order(1:min(numel(order), maxLabels)));
end
end

function localSetTrackAxis(tracks)
[rangeAll, angleAll] = localCollectTrackRangeAngle(tracks);
if isempty(rangeAll) || isempty(angleAll)
    return;
end
rangeAll = rangeAll(isfinite(rangeAll));
angleAll = angleAll(isfinite(angleAll));
if isempty(rangeAll) || isempty(angleAll)
    return;
end
xMin = min(rangeAll);
xMax = max(rangeAll);
yMin = min(angleAll);
yMax = max(angleAll);
xPad = max(0.2, 0.08 * max(xMax - xMin, 0.5));
yPad = max(2.0, 0.08 * max(yMax - yMin, 5));
xlim([max(0, xMin - xPad), xMax + xPad]);
ylim([max(-90, yMin - yPad), min(90, yMax + yPad)]);
end

function [rangeAll, angleAll] = localCollectTrackRangeAngle(tracks)
rangeAll = [];
angleAll = [];
for k = 1:numel(tracks)
    rangeAll = [rangeAll tracks(k).history.range_km]; %#ok<AGROW>
    angleAll = [angleAll tracks(k).history.angle_deg]; %#ok<AGROW>
end
end

function localSaveTrackSmallMultiples(tracks, figureFile)
trackNum = numel(tracks);
trackLen = arrayfun(@(x) numel(x.history.time_ms), tracks);
[~, order] = sort(trackLen, 'descend');
tracks = tracks(order);
panelNum = min(trackNum, 24);
colNum = 4;
rowNum = ceil(panelNum / colNum);
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [80 80 1180 max(520, 220 * rowNum)]);
tl = tiledlayout(rowNum, colNum, 'TileSpacing', 'compact', 'Padding', 'compact');
colors = localTrackColors(max(1, panelNum));
for k = 1:panelNum
    nexttile;
    h = tracks(k).history;
    plot(h.range_km, h.angle_deg, '-', 'Color', colors(k, :), 'LineWidth', 1.6);
    hold on;
    scatter(h.range_km(:), h.angle_deg(:), 24, h.velocity_mps(:), 'filled', ...
        'MarkerEdgeColor', colors(k, :));
    plot(h.range_km(1), h.angle_deg(1), 'o', 'Color', colors(k, :), ...
        'MarkerFaceColor', 'w', 'MarkerSize', 5, 'LineWidth', 1.0);
    plot(h.range_km(end), h.angle_deg(end), 's', 'Color', colors(k, :), ...
        'MarkerFaceColor', colors(k, :), 'MarkerSize', 5, 'LineWidth', 1.0);
    title(sprintf('T%d  点数%d', tracks(k).id, numel(h.time_ms)), 'FontSize', 9);
    grid on;
    xlabel('距离/km');
    ylabel('方位/deg');
    localSetSingleTrackAxis(h);
end
title(tl, sprintf('确认航迹分组图：按点数排序，显示前 %d/%d 条', panelNum, trackNum));
localExportFigure(fig, figureFile);
close(fig);
end

function localSetSingleTrackAxis(h)
x = h.range_km(isfinite(h.range_km));
y = h.angle_deg(isfinite(h.angle_deg));
if isempty(x) || isempty(y)
    return;
end
xPad = max(0.08, 0.15 * max(max(x) - min(x), 0.2));
yPad = max(1.5, 0.15 * max(max(y) - min(y), 2));
xlim([max(0, min(x) - xPad), max(x) + xPad]);
ylim([max(-90, min(y) - yPad), min(90, max(y) + yPad)]);
end

function figureDir = localResolveTrackFigureDir(config)
if isfield(config.Tracking, 'OutputDir') && ~isempty(config.Tracking.OutputDir)
    figureDir = config.Tracking.OutputDir;
else
    [outDir, outName] = fileparts(config.OutputMat);
    figureDir = fullfile(outDir, [outName '_figures']);
end
if exist(figureDir, 'dir') ~= 7
    mkdir(figureDir);
end
end

function [range_km, angle_deg] = localCollectDebugDetections(TrackDebug)
range_km = [];
angle_deg = [];
for k = 1:numel(TrackDebug)
    dets = TrackDebug(k).detections;
    if isempty(dets)
        continue;
    end
    range_km = [range_km [dets.range_km]]; %#ok<AGROW>
    angle_deg = [angle_deg [dets.angle_deg]]; %#ok<AGROW>
end
end

function velocity_mps = localCollectTrackVelocity(tracks)
velocity_mps = [];
for k = 1:numel(tracks)
    velocity_mps = [velocity_mps tracks(k).history.velocity_mps]; %#ok<AGROW>
end
end

function localExportFigure(fig, figureFile)
try
    exportgraphics(fig, figureFile, 'Resolution', 160);
catch
    saveas(fig, figureFile);
end
end

function out = localMergeStruct(defaults, override)
out = defaults;
names = fieldnames(override);
for k = 1:numel(names)
    out.(names{k}) = override.(names{k});
end
end
