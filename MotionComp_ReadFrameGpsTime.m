function frameTimeTable = MotionComp_ReadFrameGpsTime(filename, Para, datCfg, frameIndex)
% MotionComp_ReadFrameGpsTime  按存储格式文档直接读取每帧 GPS 时间。
%
% 文档《64 通道存储数据格式》给出的帧头配置：
%   1) 每帧帧头长度为 512 字节；
%   2) 采集板 A 的 GPS 时间信息位于帧头偏移 320 字节；
%   3) GPS 时间信息长度为 16 字节，ASCII，格式为 Hhmmss.ms；
%   4) 采集板 A 的 GPS 秒内计数位于帧头偏移 384 字节，长度 4 字节，
%      为 80 MHz 时钟计数值。
%
% 本函数把 GPS 时间字符串直接转换成“当天 0 点开始的毫秒数”。
% 主流程默认取首个有效 referenceTime_ms 作为基准，再按 PRI 递推每个 CPI 的时间。
% 输入 frameIndex 为 'count' 时，只返回文件中的完整帧数。

frameDataLength = Para.PRI * Para.Fs;
dataBytes = Para.Cell_num * frameDataLength * 2 * 2;
frameByteLength = localFrameByteLength(datCfg, dataBytes);
fileInfo = dir(filename);
frameCount = floor(fileInfo.bytes / frameByteLength);

if ischar(frameIndex) && strcmpi(frameIndex, 'count')
    frameTimeTable = frameCount;
    return;
end
if nargin < 4 || isempty(frameIndex)
    frameIndex = 1:frameCount;
end
frameIndex = frameIndex(:);

fid = fopen(filename, 'r', datCfg.ByteOrder);
if fid < 0
    error('无法打开 dat 文件: %s', filename);
end
cleanupObj = onCleanup(@() fclose(fid));

gpsRawText = cell(numel(frameIndex), 1);
gpsText = cell(numel(frameIndex), 1);
gpsTimeOfDay_ms = nan(numel(frameIndex), 1);
gpsSecondCounter = nan(numel(frameIndex), 1);
gpsSecondInSecond_ms = nan(numel(frameIndex), 1);
frameStartByte = double(frameIndex - 1) * frameByteLength;

for k = 1:numel(frameIndex)
    frameOffset = frameStartByte(k);

    status = fseek(fid, frameOffset + datCfg.GpsValueOffsetBytes, 'bof');
    if status ~= 0
        continue;
    end
    raw = fread(fid, datCfg.GpsValueBytes, '*char')';
    raw(raw == 0) = ' ';
    gpsRawText{k} = strtrim(raw);
    gpsText{k} = localNormalizeGpsText(gpsRawText{k}, datCfg);
    gpsTimeOfDay_ms(k) = localParseGpsAsciiMs(gpsText{k});

    if isfield(datCfg, 'GpsSecondCounterOffsetBytes') && ~isempty(datCfg.GpsSecondCounterOffsetBytes)
        status = fseek(fid, frameOffset + datCfg.GpsSecondCounterOffsetBytes, 'bof');
        if status == 0
            counter = fread(fid, 1, 'uint32=>double');
            if ~isempty(counter)
                gpsSecondCounter(k) = counter;
                gpsSecondInSecond_ms(k) = counter / datCfg.GpsSecondCounterClockHz * 1000;
            end
        end
    end
end

referenceTime_ms = localUnwrapDayMs(gpsTimeOfDay_ms);

frameTimeTable = table(frameIndex, frameStartByte, gpsRawText, gpsText, gpsTimeOfDay_ms, ...
    referenceTime_ms, gpsSecondCounter, gpsSecondInSecond_ms, ...
    'VariableNames', {'frameIndex', 'frameStartByte', 'gpsRawText', 'gpsTimeText', ...
    'gpsTimeOfDay_ms', 'referenceTime_ms', 'gpsSecondCounter', ...
    'gpsSecondInSecond_ms'});
clear cleanupObj
end

function frameByteLength = localFrameByteLength(datCfg, dataBytes)
if isfield(datCfg, 'FrameByteLength') && ~isempty(datCfg.FrameByteLength)
    frameByteLength = datCfg.FrameByteLength;
else
    frameByteLength = datCfg.FrameHeaderBytes + dataBytes;
end
end

function fixedText = localNormalizeGpsText(txt, datCfg)
fixedText = regexprep(strtrim(txt), '[^0-9\.]', '');
if isfield(datCfg, 'GpsTextReverse') && datCfg.GpsTextReverse && ~isempty(fixedText)
    fixedText = fixedText(end:-1:1);
end
end

function msOfDay = localParseGpsAsciiMs(txt)
txt = regexprep(txt, '[^0-9\.\+\-]', '');
value = str2double(txt);
if ~isfinite(value)
    msOfDay = nan;
    return;
end

% 文档格式为 Hhmmss.ms，例如 123456.789 表示 12:34:56.789。
% 若数值小于 100，按“秒值”理解，转换为毫秒。
if abs(value) < 100
    msOfDay = value * 1000;
else
    hh = floor(value / 10000);
    mm = floor((value - hh * 10000) / 100);
    ss = value - hh * 10000 - mm * 100;
    msOfDay = (hh * 3600 + mm * 60 + ss) * 1000;
end
end

function t = localUnwrapDayMs(t)
dayMs = 24 * 3600 * 1000;
dayOffset = 0;
for k = 2:numel(t)
    if ~isfinite(t(k)) || ~isfinite(t(k - 1))
        continue;
    end
    if t(k) + dayOffset < t(k - 1) - 12 * 3600 * 1000
        dayOffset = dayOffset + dayMs;
    end
    t(k) = t(k) + dayOffset;
end
end
