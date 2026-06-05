function motion = MotionComp_LoadShipVelocity(fileName)
% MotionComp_LoadShipVelocity  读取船速、航向和姿态时间序列。
%
% 推荐船速文件列名：
%   weekTime, v_north, v_east, v_down, heading, roll, pitch
%
% 本项目中的 weekTime 定义为“当天 0 点开始的毫秒数”，不是秒。
% 函数内部统一把时间保存为 time_ms，用它与 dat 的 referenceTime_ms 对齐。

motion.time_ms = [];
motion.time_s = [];
motion.v_north = [];
motion.v_east = [];
motion.v_down = [];
motion.heading = [];
motion.roll = [];
motion.pitch = [];
motion.hasHeading = false;
motion.hasRoll = false;
motion.hasPitch = false;
motion.valid = false;

if nargin < 1 || isempty(fileName)
    return;
end
if exist(fileName, 'file') ~= 2
    error('船速文件不存在: %s', fileName);
end

[~, ~, ext] = fileparts(fileName);
if strcmpi(ext, '.mat')
    raw = load(fileName);
    data = localExtractContainer(raw);
else
    data = readtable(fileName);
end

[timeValue, timeColumnName] = localGetColumn(data, {'weekTime', 'week_time', ...
    'gpsWeekTime', 'gps_week_time', 'time_ms', 'timeMillisecond', ...
    'time_s', 'times', 'time', 't'});
vNorth = localGetColumn(data, {'v_north', 'vnorth', 'vNorth', 'vn', 'north'});
vEast = localGetColumn(data, {'v_east', 'veast', 'vEast', 've', 'east'});
vDown = localGetColumn(data, {'v_down', 'vdown', 'vDown', 'vd', 'down'});
heading = localGetColumn(data, {'heading', 'yaw', 'course', ...
    'radarHeading', 'radar_heading'});
roll = localGetColumn(data, {'roll', 'shipRoll', 'ship_roll', 'platformRoll', ...
    'platform_roll'});
pitch = localGetColumn(data, {'pitch', 'shipPitch', 'ship_pitch', ...
    'platformPitch', 'platform_pitch'});

if isempty(timeValue) || isempty(vNorth) || isempty(vEast)
    error('船速文件中至少需要 weekTime/time、v_north、v_east 三列或变量。');
end
if isempty(vDown)
    vDown = zeros(size(vNorth));
end
hasHeading = ~isempty(heading);
if ~hasHeading
    heading = zeros(size(vNorth));
end
hasRoll = ~isempty(roll);
if ~hasRoll
    roll = zeros(size(vNorth));
end
hasPitch = ~isempty(pitch);
if ~hasPitch
    pitch = zeros(size(vNorth));
end

time_ms = localToMilliseconds(timeValue(:), timeColumnName);
vNorth = double(vNorth(:));
vEast = double(vEast(:));
vDown = double(vDown(:));
heading = double(heading(:));
roll = double(roll(:));
pitch = double(pitch(:));
n = min([numel(time_ms), numel(vNorth), numel(vEast), numel(vDown), ...
    numel(heading), numel(roll), numel(pitch)]);
valid = isfinite(time_ms(1:n)) & isfinite(vNorth(1:n)) & isfinite(vEast(1:n)) & ...
    isfinite(vDown(1:n)) & isfinite(heading(1:n)) & isfinite(roll(1:n)) & ...
    isfinite(pitch(1:n));

motion.time_ms = time_ms(valid);
motion.v_north = vNorth(valid);
motion.v_east = vEast(valid);
motion.v_down = vDown(valid);
motion.heading = heading(valid);
motion.roll = roll(valid);
motion.pitch = pitch(valid);
[motion.time_ms, order] = sort(motion.time_ms);
motion.time_s = motion.time_ms / 1000;
motion.v_north = motion.v_north(order);
motion.v_east = motion.v_east(order);
motion.v_down = motion.v_down(order);
motion.heading = motion.heading(order);
motion.roll = motion.roll(order);
motion.pitch = motion.pitch(order);
motion.hasHeading = hasHeading;
motion.hasRoll = hasRoll;
motion.hasPitch = hasPitch;
motion.valid = ~isempty(motion.time_ms);
end

function data = localExtractContainer(raw)
names = fieldnames(raw);
for k = 1:numel(names)
    if istable(raw.(names{k}))
        data = raw.(names{k});
        return;
    end
end
for k = 1:numel(names)
    if isstruct(raw.(names{k}))
        data = raw.(names{k});
        return;
    end
end
data = raw;
end

function [col, matchedName] = localGetColumn(data, candidates)
col = [];
matchedName = '';
if istable(data)
    names = data.Properties.VariableNames;
    for candidateIdx = 1:numel(candidates)
        for k = 1:numel(names)
            if localNameMatch(names{k}, candidates(candidateIdx))
                col = data.(names{k});
                matchedName = names{k};
                return;
            end
        end
    end
elseif isstruct(data)
    names = fieldnames(data);
    for candidateIdx = 1:numel(candidates)
        for k = 1:numel(names)
            if localNameMatch(names{k}, candidates(candidateIdx))
                col = localStructFieldToColumn(data, names{k});
                matchedName = names{k};
                return;
            end
        end
    end
end
end

function col = localStructFieldToColumn(data, fieldName)
values = {data.(fieldName)};
if isempty(values)
    col = [];
elseif isscalar(values)
    col = values{1};
elseif all(cellfun(@(x) isnumeric(x) && isscalar(x), values))
    col = cellfun(@double, values(:));
else
    try
        col = vertcat(values{:});
    catch
        col = cell2mat(values(:));
    end
end
end

function tf = localNameMatch(name, candidates)
normName = regexprep(name, '[^a-zA-Z0-9]', '');
tf = false;
for k = 1:numel(candidates)
    normCandidate = regexprep(candidates{k}, '[^a-zA-Z0-9]', '');
    if strcmpi(normName, normCandidate)
        tf = true;
        return;
    end
end
end

function time_ms = localToMilliseconds(t, timeColumnName)
if isa(t, 'datetime')
    time_ms = milliseconds(t - dateshift(t, 'start', 'day'));
elseif isa(t, 'duration')
    time_ms = milliseconds(t);
else
    t = double(t);
    if localNameMatch(timeColumnName, {'weekTime', 'week_time', 'gpsWeekTime', ...
            'gps_week_time', 'time_ms', 'timeMillisecond'})
        time_ms = t;
    else
        time_ms = t * 1000;
    end
end

dayMs = 24 * 3600 * 1000;
if any(abs(time_ms) >= dayMs)
    time_ms = mod(time_ms, dayMs);
end
end
