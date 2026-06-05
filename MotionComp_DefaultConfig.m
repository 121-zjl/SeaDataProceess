function config = MotionComp_DefaultConfig()
% MotionComp_DefaultConfig  船载雷达运动补偿检测流程的默认配置。
%
% 用法示例：
%   config = MotionComp_DefaultConfig();
%   config.DatPath = 'D:\你的dat数据文件夹';
%   config.MotionFile = 'D:\你的船速航向文件.csv';
%   [Detect_Result, Debug] = MotionComp_Batch_NoUI(config);
%
% 说明：
%   这份配置把原 GUI 中的主要参数搬到代码里，便于逐项调试。
%   需要重点核对 Dat.FrameHeaderBytes、MotionFile、RadarBoresightAzimuthDeg。

rootDir = fileparts(mfilename('fullpath'));

config.DatPath = rootDir;                 % dat 数据目录
config.DatPattern = '*.dat';              % dat 文件匹配表达式，建议按实测文件名收窄
config.DataFileStartIndex = 1;            % 从目录排序后的第几个 dat 开始处理
config.DataFileEndIndex = inf;            % 处理到第几个 dat
config.OutputMat = fullfile(rootDir, 'Detect_Result_motion_comp.mat');
config.CalibrationDir = rootDir;          % DBF_coef、DBF_angle_h 等校准文件目录
config.MotionFile = '';                   % 船速文件，支持 mat/csv/xlsx；为空时按 0 速度处理
config.RangeSegmentIndex = 1;             % 当前先处理一个距离段，默认第 1 段
config.OneSegmentLength = 1024;           % 分块读取脉冲数
config.EnableRecognition = true;          % 是否执行微多普勒特征和 ATR
config.SaveDebug = true;                  % 是否保存每个 CPI 的船速/杂波中心/点迹等调试信息
config.Verbose = true;

% 时间轴设置。帧头 GPS 字符串可能不是每帧刷新，因此 CPI 时间默认用
% “本 dat 第一帧 GPS 时间 + (CPI 起始帧号 - 第一帧号) * PRI”递推。
config.Time.UsePriBasedCpiTime = true;
config.Time.RadarTimeCorrection_ms = 18000; % 雷达时间比真实时间慢 18 s，因此匹配 weekTime 前给雷达时间加 18000 ms

% 无 UI 可视化设置。开启后，每个 CPI 保存两张 PNG：CFAR 图和点迹距离-方位-速度图。
config.Visualization.Enable = true;
config.Visualization.OutputDir = '';      % 为空时自动保存到 输出 mat 同名的 _figures 文件夹
config.Visualization.MaxCpiFigures = inf; % 调试时可改成较小数值，例如 20

% 多目标跟踪参数。跟踪输入为每个 CPI 点迹凝聚后的 Spot_Out_Struct。
config.Tracking.Enable = true;            % 是否执行航迹跟踪
config.Tracking.MinConfirmHits = 3;       % 至少关联到几次点迹后确认为有效航迹
config.Tracking.MinTrackLength = 3;       % 输出航迹至少包含几个实测点
config.Tracking.MaxMisses = 2;            % 连续丢失超过该次数后删除航迹
config.Tracking.GateDistance_m = 350;     % 位置关联门限，单位 m
config.Tracking.GateVelocity_mps = 25;    % 径向速度辅助门限，单位 m/s
config.Tracking.VelocityCostWeight = 0.25;% 关联代价中速度差的权重
config.Tracking.MeasurementNoise_m = 60;  % 量测噪声标准差，单位 m
config.Tracking.InitialVelocityStd_mps = 80;
config.Tracking.ProcessNoise_mps2 = 20;   % 恒速模型过程噪声，单位 m/s^2
config.Tracking.UseGroundVelocity = true; % 优先使用 velocityGround 做速度辅助
config.Tracking.IgnoreFalseAtr = true;    % 若 ATR 标出 isFalse，则不送入跟踪
config.Tracking.SaveFigure = true;        % 保存航迹总览图
config.Tracking.OutputDir = '';           % 为空时保存到输出 mat 同名 _figures 文件夹
config.Tracking.PlotBackgroundDetections = true; % 航迹图中是否淡灰显示所有点迹
config.Tracking.PlotShowLabels = true;     % 是否在总览图中标注航迹编号
config.Tracking.PlotLabelMinTrackLength = 4; % 至少包含几个点才标注编号，避免标签过密
config.Tracking.PlotMaxLabels = 18;        % 总览图最多标注多少条航迹编号
config.Tracking.PlotSaveSmallMultiples = true; % 额外保存按航迹编号分组的小图，便于密集区查看

% dat 帧格式，按《64 通道存储数据格式》配置：
% 帧头 512 字节；采集板 A 的 GPS 时间位于偏移 320 字节，长度 16，ASCII；
% 采集板 A 的 GPS 秒内计数位于偏移 384 字节，长度 4，为 80 MHz 计数。
config.Dat.FrameHeaderBytes = 512;        % IQ 数据起始字节；若实测格式不同请修改
config.Dat.FrameByteLength = [];          % 为空时自动用 FrameHeaderBytes + IQ 数据字节数
config.Dat.GpsValueOffsetBytes = 320;
config.Dat.GpsValueBytes = 16;
config.Dat.GpsFormat = 'gps_ascii_hhmmss';
config.Dat.GpsTextReverse = true;          % 实测帧头 GPS 字符串为倒序保存，例如 00.806590 需修正为 095608.00
config.Dat.GpsSecondCounterOffsetBytes = 384;
config.Dat.GpsSecondCounterBytes = 4;
config.Dat.GpsSecondCounterClockHz = 80e6;
config.Dat.ByteOrder = 'ieee-le';
config.Dat.UsePriWhenGpsRepeats = false;  % 保留兼容字段；CPI 时间由 config.Time.UsePriBasedCpiTime 控制

% 运动补偿参数。v_north/v_east/v_down 为 NED 坐标系，v_down 向下为正。
% 若船速文件含 heading 列，则 RadarBoresightAzimuthDeg 表示雷达相对 heading 的安装偏置；
% 若无 heading 列，则它表示雷达阵面法线相对正北的绝对方位角。顺时针为正。
% 若船速文件含 roll/pitch 列，则用于把雷达坐标测角修正到船体水平坐标系。
config.MotionComp.RadarBoresightAzimuthDeg = 0;
config.MotionComp.RadarBoresightElevationDeg = 0;
config.MotionComp.VerticalAngleDeg = 0;          % 当前处理俯仰波束的近似俯仰角
config.MotionComp.EnableAttitudeCompensation = true; % 用 roll/pitch 修正波束指向和点迹方位/俯仰
config.MotionComp.RollSign = 1;                  % roll 符号修正；若补偿方向相反改为 -1
config.MotionComp.PitchSign = 1;                 % pitch 符号修正；若补偿方向相反改为 -1
config.MotionComp.DopplerSign = 1;               % 静止杂波偏移方向不符时改为 -1
config.MotionComp.MinNotchHalfWidthBins = 2;     % 静止杂波抑制半宽，单位 Doppler bin
config.MotionComp.NotchExtraBins = 1;            % 在原 Doppler_Off_Ratio 基础上额外扩展
config.MotionComp.SuppressMethod = 'zero';       % 目前实现 zero

% 改进 CFAR 参数：参考单元避开由船速和 heading 预测出的静止杂波带。
config.CFAR.RefCellNum = 16;             % 单侧参考单元数
config.CFAR.GuardCellNum = 4;            % 单侧保护单元数
config.CFAR.OrderRate = 0.65;            % OS-CFAR 排序位置，0.5 近似中位数
config.CFAR.MinRefCellNum = 8;           % 参考单元不足时启用全局背景估计
config.CFAR.NoiseTrimRate = 0.70;        % 背景噪声估计只取较小的前 70%
config.CFAR.GlobalNoiseScale = 1.0;
config.CFAR.MaskStaticClutter = true;    % 静止杂波预测带内不输出点迹

Para.f0 = 1360;                          % MHz，载频
Para.d0 = 0.122;                         % 阵元间距
Para.Cell_num = 64;
Para.Valid_Cell_num = 64;
Para.Start_point = 1;
Para.End_point = 1000;
Para.File_num = 1;
Para.Channel_num = 1;
Para.Pulse_Width = 2;                    % us
Para.Band_Width = 4;                     % MHz
Para.PRI = 200;                          % us
Para.Fs = 5;                             % MHz
Para.Data_File_num = 1;
Para.Frame_Length = 1000;
Para.Frame_Num_One_File = 8192;
Para.Beam_Num = 16;
Para.Doppler_Channel_Num = 7;
Para.CFAR_Threshold = 30;
Para.Doppler_th = 8;
Para.Range_th = 3;
Para.Azimuth_th = 3;
Para.Match_Range_th = 5;
Para.Match_Velocity_th = 5;
Para.Range_Segment_Num = 1;

Para.Start_Num = [1 1229 0 0];
Para.End_Num = [1000 1740 0 0];
Para.Acc_Frame_Num = [1024 1024 0 0];
Para.Doppler_Off_Ratio = [0.00125 0.01 0.01 0.01];
Para.Acc_Method = [1 2 2 2];             % 1: MTD；2: Keystone，非 UI 新版默认只跑 MTD

Para.PPI_Max_Range = 30;
Para.PPI_Min_Range = 0;
Para.PPI_Min_Velocity = 2;
Para.PPI_Max_Velocity = 500;
Para.PPI_Min_Vertical = -3;
Para.PPI_Max_Vertical = 10;
Para.Extreme_Ratio = 3;
Para.Extreme_Num = 10;
Para.Equivalent_Var = 50;
Para.Doppler_Length = 3;
Para.Theta_Begin = -45;
Para.Theta_interval = 0.1;
Para.Theta_End = 45;
Para.Freq_Band = 1;
Para.Beam_Overlap = 1;
Para.Cal_Inner_Outer = 1;
Para.Compensate_coef = ones(1, Para.Cell_num);

% 实时处理程序存储顺序。
Para.Channel_seq = [ ...
    1 2 3 4 5 6 7 8 33 34 35 36 37 38 39 40 ...
    9 10 11 12 13 14 15 16 41 42 43 44 45 46 47 48 ...
    17 18 19 20 21 22 23 24 49 50 51 52 53 54 55 56 ...
    25 26 27 28 29 30 31 32 57 58 59 60 61 62 63 64];

% DBF 系数对应通道顺序。
Para.Channel_seq_dbf = [ ...
    1 2 33 34 3 4 35 36 9 10 41 42 11 12 43 44 ...
    17 18 49 50 19 20 51 52 25 26 57 58 27 28 59 60 ...
    5 6 37 38 7 8 39 40 13 14 45 46 15 16 47 48 ...
    21 22 53 54 23 24 55 56 29 30 61 62 31 32 63 64];

config.Para = Para;
end
