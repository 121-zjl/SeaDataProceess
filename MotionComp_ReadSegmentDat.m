function Array_Mat_complex = MotionComp_ReadSegmentDat(filename, pulseStartID, pulseNum, Para, datCfg)
% MotionComp_ReadSegmentDat  按新 dat 帧头格式读取一段 IQ 数据。
%
% 每帧结构按配置理解为：
%   [FrameHeaderBytes 字节帧头，含 GPS char16] + [64 通道 I/Q int16 交织数据]
% 其中 I/Q 排列与原 function_Read_N_L_BAND_DBF_V3 保持一致。

frameDataLength = Para.PRI * Para.Fs;
arrayNum = Para.Cell_num;
dataValueCount = arrayNum * frameDataLength * 2;
dataBytes = dataValueCount * 2;
frameByteLength = localFrameByteLength(datCfg, dataBytes);
dataOffsetBytes = datCfg.FrameHeaderBytes;

fid = fopen(filename, 'r', datCfg.ByteOrder);
if fid < 0
    error('无法打开 dat 文件: %s', filename);
end
cleaner = onCleanup(@() fclose(fid));

readData = zeros(dataValueCount, pulseNum);
for pulseCnt = 1:pulseNum
    frameIndex = pulseStartID + pulseCnt - 1;
    offset = (frameIndex - 1) * frameByteLength + dataOffsetBytes;
    status = fseek(fid, offset, 'bof');
    if status ~= 0
        error('定位 dat 帧失败: file=%s, frame=%d, offset=%d', filename, frameIndex, offset);
    end
    oneFrame = fread(fid, dataValueCount, 'int16=>double');
    if numel(oneFrame) ~= dataValueCount
        error('读取 dat 帧失败: file=%s, frame=%d, expected=%d, got=%d', ...
            filename, frameIndex, dataValueCount, numel(oneFrame));
    end
    readData(:, pulseCnt) = oneFrame;
end

readData = reshape(readData, 2 * arrayNum, frameDataLength, pulseNum);
dataI = readData(1:2:end, :, :);
dataQ = readData(2:2:end, :, :);
Array_Mat_complex = permute(dataI + 1i * dataQ, [1 3 2]);
end

function frameByteLength = localFrameByteLength(datCfg, dataBytes)
if isfield(datCfg, 'FrameByteLength') && ~isempty(datCfg.FrameByteLength)
    frameByteLength = datCfg.FrameByteLength;
else
    frameByteLength = datCfg.FrameHeaderBytes + dataBytes;
end
end
