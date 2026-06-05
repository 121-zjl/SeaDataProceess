%% Run_MotionComp_NoUI
% 船载雷达运动补偿检测的一键执行脚本。
% 先修改下面“用户参数设置”区域，再在 MATLAB 中运行本文件。

clear;
clc;

thisDir = fileparts(mfilename('fullpath'));
addpath(thisDir);

%% 用户参数设置
% dat 数据所在文件夹。默认使用当前代码文件夹的上一级目录。
%datFolder = fileparts(thisDir);
datFolder = thisDir;

% dat 文件名匹配规则。'*.dat' 表示处理所有 dat 文件；
% 也可以写成指定文件名，例如 'SUM1006_32.dat'。
datPattern = '*.dat';

% 船速/航向/姿态文件。支持 .csv、.xlsx、.mat。
% 必需列或变量：weekTime，以及 v_north、v_east、v_down。
% 可选列或变量：heading。若存在，则按时间匹配后作为随时间变化的船头/雷达航向。
% 可选列或变量：roll、pitch。若存在，则用于修正目标方位和俯仰，并修正静止杂波预测 LOS。
% 为空字符串时，程序按平台速度为 0 运行，适合先检查流程。
motionFile = 'D:\matlab_Project\船上数据处理\代码-self\175028.mat';

% 时间对齐方式已固定：
%   船速文件 weekTime = 当天 0 点开始的毫秒数；
%   dat 帧头 GPS 时间原始字符串按实测倒序修正，例如 00.806590 -> 095608.00；
%   修正后按 hhmmss.ms 转换成当天 0 点开始的毫秒数；
%   雷达时间比真实船速时间慢 18 s，因此匹配 weekTime 前给雷达时间加 18000 ms；
%   每个 CPI 的时间 = 首帧 GPS 毫秒 + (CPI 起始帧号 - 首帧号) * PRI；
%   递推后的 CPI 毫秒时间与 weekTime 做最近时间匹配。
radarTimeCorrection_ms = 18 * 1000;

% 雷达阵面法线方位角，单位为度。
% 若船速文件含 heading 列，这里表示雷达相对 heading 的固定安装偏角；
% 若 heading 已经是雷达真实指向，这里填 0。
% 若船速文件没有 heading 列，这里表示雷达相对正北的绝对方位角。
radarBoresightAzimuthDeg = 0;

% 若预测的静止杂波 Doppler 偏移方向与 RD 图相反，将 1 改为 -1。
dopplerSign = 1;

% 是否保存每个 CPI 的可视化图片。
% 每个 CPI 保存两张图：CFAR 后 RD 检测图、点迹距离-方位-速度图。
visualizationEnable = true;

% 调试时可限制图片数量，例如只看前 2 个 CPI 就填 2；inf 表示全部保存。
maxCpiFigures = inf;

% 图片输出目录。为空时自动生成“结果 mat 文件名_figures”文件夹。
visualizationOutputDir = '';

% 是否在点迹凝聚后执行多目标跟踪。
trackingEnable = true;

% 跟踪关联门限。目标机动较大或漏关联较多时可适当增大。
trackingGateDistance_m = 350;
trackingGateVelocity_mps = 25;

% 航迹确认和删除参数。
trackingMinConfirmHits = 4;
trackingMaxMisses = 2;

% dat 帧结构参数，按《64 通道存储数据格式》配置：
%   每帧 = 512 字节帧头 + 64 通道 * PRI*Fs 点 * I/Q int16 数据；
%   采集板 A 的 GPS 时间位于帧头偏移 320 字节，长度 16，ASCII。
frameHeaderBytes = 512;
gpsValueOffsetBytes = 320;
gpsValueBytes = 16;
gpsTextReverse = true;

% dat 文件处理范围。dataFileEndIndex = inf 表示处理所有匹配文件。
% 调试时建议 dataFileEndIndex = dataFileStartIndex，只跑一个文件。
dataFileStartIndex = 1;
dataFileEndIndex = inf;

% 输出结果文件名。默认带时间戳，避免覆盖之前结果。
timeStamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
outputMat = fullfile(thisDir, ['Detect_Result_motion_comp_' timeStamp '.mat']);

%% 生成配置结构体
config = MotionComp_DefaultConfig();
config.DatPath = datFolder;
config.DatPattern = datPattern;
config.MotionFile = motionFile;
config.OutputMat = outputMat;
config.CalibrationDir = thisDir;
config.DataFileStartIndex = dataFileStartIndex;
config.DataFileEndIndex = dataFileEndIndex;

config.Dat.FrameHeaderBytes = frameHeaderBytes;
config.Dat.GpsValueOffsetBytes = gpsValueOffsetBytes;
config.Dat.GpsValueBytes = gpsValueBytes;
config.Dat.GpsTextReverse = gpsTextReverse;
config.Time.RadarTimeCorrection_ms = radarTimeCorrection_ms;

config.MotionComp.RadarBoresightAzimuthDeg = radarBoresightAzimuthDeg;
config.MotionComp.DopplerSign = dopplerSign;
config.Visualization.Enable = visualizationEnable;
config.Visualization.MaxCpiFigures = maxCpiFigures;
config.Visualization.OutputDir = visualizationOutputDir;
config.Tracking.Enable = trackingEnable;
config.Tracking.GateDistance_m = trackingGateDistance_m;
config.Tracking.GateVelocity_mps = trackingGateVelocity_mps;
config.Tracking.MinConfirmHits = trackingMinConfirmHits;
config.Tracking.MaxMisses = trackingMaxMisses;

%% 执行检测流程
fprintf('无 UI 运动补偿雷达检测开始。\n');
fprintf('代码文件夹 : %s\n', thisDir);
fprintf('dat 文件夹 : %s\n', config.DatPath);
fprintf('dat 匹配式 : %s\n', config.DatPattern);
if isempty(config.MotionFile)
    fprintf('船速文件   : 空，按平台速度为 0 运行。\n');
else
    fprintf('船速文件   : %s\n', config.MotionFile);
end
fprintf('输出文件   : %s\n\n', config.OutputMat);

[Detect_Result, Debug, Track_Result, TrackDebug] = MotionComp_Batch_NoUI(config);

%% 输出简要统计并把变量放入 MATLAB 工作区
resultNum = numel(Detect_Result.Range_Segment);
fprintf('\n处理完成。CPI 结果数量: %d\n', resultNum);
fprintf('结果已保存到: %s\n', config.OutputMat);

if resultNum > 0
    spotCount = zeros(resultNum, 1);
    for k = 1:resultNum
        spotCount(k) = Detect_Result.Spot_Out_Struct{k}.SpotNum;
    end
    fprintf('航迹融合前的点迹总数: %d\n', sum(spotCount));
    fprintf('单个 CPI 最大点迹数: %d\n', max(spotCount));
end

if trackingEnable && ~isempty(Track_Result)
    fprintf('确认航迹数量: %d\n', Track_Result.Summary.ConfirmedTrackNum);
    if isfield(Track_Result, 'FigureFile') && ~isempty(Track_Result.FigureFile)
        fprintf('航迹总览图: %s\n', Track_Result.FigureFile);
    end
end

assignin('base', 'Detect_Result', Detect_Result);
assignin('base', 'Debug', Debug);
assignin('base', 'Track_Result', Track_Result);
assignin('base', 'TrackDebug', TrackDebug);
assignin('base', 'config', config);
